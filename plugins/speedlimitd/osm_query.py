#!/usr/bin/env python3
"""Lightweight offline OSM tile reader — replaces mapd Go binary for real-time queries.

Reads pre-downloaded Cap'n Proto tile files, finds the nearest way to the
current GPS position, and returns road context (wayRef, roadName, speedLimit,
lanes, roadContext).

Tile loading (capnp parse + Python conversion) runs in a background thread
so the caller's main loop is never blocked.
"""
import os
import math
import time
import logging
import threading

from config import MEDIA_DIR

log = logging.getLogger("osm_query")

# catpilot's own tiles (with highwayType and per-lane maxspeed), built monthly
# by CI and downloaded through Connect-on-Device. This is the ONLY tile source:
# pfeifer's offline/ dir was removed from speedlimitd on 2026-12-11 and is
# ignored if it is still on disk.
HW_TILE_DIR = os.path.join(MEDIA_DIR, "0/osm/offline_hw")
SCHEMA_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "osm_reader.capnp")
TILE_SIZE = 0.25  # degrees per tile
MAX_WAY_DISTANCE = 50.0  # meters — ignore ways farther than this

# Approximate meters per degree at mid-latitudes
LAT_DEG_TO_M = 111_320.0
LON_DEG_TO_M = 111_320.0 * 0.85  # cos(31°) ≈ 0.85 for Shanghai

# exit_context: what exit_slow.py needs to know about the map (DESIGN.md "Slowing down for exits")
RAMP_BEHIND_M, RAMP_AHEAD_M = 40.0, 400.0   # a ramp is listed while its first node is in this range
RAMP_COS = math.cos(math.radians(45.0))     # its first segment points along the heading
WAY_COS = math.cos(math.radians(30.0))      # the way under the car runs along the heading
WAY_MAX_M = 99.0                            # a way farther than this is not under the car
CONTEXT_BOX_M = 450.0                       # ways outside this box around the car are skipped


def _is_expressway_ref(ref: str) -> bool:
  """Check if a wayRef indicates a controlled-access expressway.

  G-prefixed refs are national expressways (国家高速).
  S-prefixed refs are provincial, but only S1-S99 are expressways (省级高速).
  S100+ are provincial general roads (普通省道) — urban arterials, not freeways.
  """
  if ref.startswith('G'):
    return True
  if ref.startswith('S'):
    num = ref[1:]
    return len(num) <= 2 and num.isdigit()
  return False


def _tile_relpath(lat: float, lon: float) -> str:
  """Relative tile path (lat_dir/lon_dir/fname) for a GPS coordinate."""
  min_lat = math.floor(lat / TILE_SIZE) * TILE_SIZE
  min_lon = math.floor(lon / TILE_SIZE) * TILE_SIZE
  max_lat = min_lat + TILE_SIZE
  max_lon = min_lon + TILE_SIZE

  lat_dir = str(int(math.floor(lat / 2) * 2))
  lon_dir = str(int(math.floor(lon / 2) * 2))

  fname = f"{min_lat:.6f}_{min_lon:.6f}_{max_lat:.6f}_{max_lon:.6f}"
  return os.path.join(lat_dir, lon_dir, fname)


def _hw_tile_path(lat: float, lon: float) -> str:
  """Get the offline_hw tile file path for a GPS coordinate."""
  return os.path.join(HW_TILE_DIR, _tile_relpath(lat, lon))


def _point_to_segment_distance(px, py, ax, ay, bx, by):
  """Distance from point (px,py) to line segment (ax,ay)-(bx,by) in meters."""
  dx, dy = bx - ax, by - ay
  if dx == 0 and dy == 0:
    return math.sqrt(((px - ax) * LON_DEG_TO_M) ** 2 + ((py - ay) * LAT_DEG_TO_M) ** 2)
  t = max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
  cx, cy = ax + t * dx, ay + t * dy
  return math.sqrt(((px - cx) * LON_DEG_TO_M) ** 2 + ((py - cy) * LAT_DEG_TO_M) ** 2)


def _parse_tile(schema, path):
  """Parse a capnp tile file into plain Python tuples (runs in background thread).

  Capnp reader objects have a cumulative traversal limit — repeated iteration
  of a cached message eventually throws KjException. Converting to plain Python
  on load avoids this and makes warm queries ~5x faster.
  """
  with open(path, 'rb') as f:
    data = f.read()
  offline = schema.Offline.from_bytes_packed(
    data, traversal_limit_in_words=len(data) * 8,
  )
  ways = []
  for way in offline.ways:
    nodes = [(n.longitude, n.latitude) for n in way.nodes]
    if len(nodes) < 2:
      continue
    ways.append((
      way.minLat, way.maxLat, way.minLon, way.maxLon,
      nodes,
      way.ref or '', way.name or '',
      way.maxSpeed, way.maxSpeedForward, way.lanes,
      way.highwayType or '',
    ))
  return ways


class OsmTileReader:
  def __init__(self):
    try:
      import capnp
      self.schema = capnp.load(SCHEMA_PATH)
    except (ImportError, OSError):
      self.schema = None
      log.warning("capnp not available — OSM tile queries disabled")
    self._tile_cache = {}   # path -> (ways, timestamp)
    self._cache_ttl = 300   # seconds
    self._loading = set()   # paths currently being loaded in background
    self.tile_missing = False  # last query found no tile file at all (UI warning)

  def _load_tile_bg(self, path: str):
    """Background thread: parse tile and store in cache."""
    try:
      ways = _parse_tile(self.schema, path)
      self._tile_cache[path] = (ways, time.monotonic())

      # Evict old tiles
      if len(self._tile_cache) > 10:
        oldest = min(self._tile_cache, key=lambda k: self._tile_cache[k][1])
        del self._tile_cache[oldest]
    except Exception as e:
      log.warning("Failed to load tile %s: %s", path, e)
    finally:
      self._loading.discard(path)

  def _get_tile(self, path: str):
    """Return cached ways or kick off background load. Never blocks."""
    if path in self._tile_cache:
      cached, ts = self._tile_cache[path]
      if time.monotonic() - ts < self._cache_ttl:
        return cached
      # Cache expired — reload in background, return stale data meanwhile
      if path not in self._loading:
        self._loading.add(path)
        threading.Thread(target=self._load_tile_bg, args=(path,), daemon=True).start()
      return cached

    if not os.path.exists(path):
      return None

    # First load — start background thread, return None this cycle
    if path not in self._loading:
      self._loading.add(path)
      threading.Thread(target=self._load_tile_bg, args=(path,), daemon=True).start()
    return None

  def query(self, lat: float, lon: float) -> dict | None:
    """Find the nearest way to the given GPS position.

    Returns dict with wayRef, wayName, speedLimit, lanes, roadContext, distance,
    refDistances, or None if no tile loaded yet or no nearby way. Never blocks
    on I/O.

    `refDistances` is {ref: nearest 2D polyline distance in meters} over every
    REF-carrying candidate way considered this query (all ways passing the
    bbox pre-filter — a superset of the MAX_WAY_DISTANCE nearest-match set, so a
    held expressway ref 25-50 m off still shows up with its true distance rather
    than looking absent). Its purpose is the caller's margin-rule G/S hold
    release (speedlimitd _eval_gs_margin_release / GS_RELEASE_MARGIN_M): while
    holding an expressway the caller compares the held ref's distance here
    against the matched way's distance — the matched way decisively closer, or
    the held ref absent, means the car has diverged from it (genuine exit); a
    held ref co-located with the matched way means a stacked mis-match.
    """
    if self.schema is None:
      return None

    # offline_hw is the only tile source. History: until 2026-12-11 this fell
    # back to pfeifer's downloaded tiles (offline/), which carry no highwayType
    # and drop `maxspeed:lanes` (so they can never hold an S20-style per-lane
    # limit, however fresh); the fallback was removed when COD switched to
    # catpilot's own published build. Do not re-add it.
    path = _hw_tile_path(lat, lon)
    if os.path.exists(path):
      self.tile_missing = False
    else:
      # No offline_hw tile file — area not covered by the installed tiles.
      # Distinct from "tile present but still loading" (not missing).
      self.tile_missing = True
      return None
    ways = self._get_tile(path)
    if ways is None:
      return None

    best_dist = MAX_WAY_DISTANCE
    best_way = None
    ref_distances: dict[str, float] = {}

    for way in ways:
      min_lat, max_lat, min_lon, max_lon, nodes = way[:5]

      # Quick bounding box check
      if lat < min_lat - 0.001 or lat > max_lat + 0.001:
        continue
      if lon < min_lon - 0.001 or lon > max_lon + 0.001:
        continue

      min_seg_dist = float('inf')
      for i in range(len(nodes) - 1):
        d = _point_to_segment_distance(
          lon, lat,
          nodes[i][0], nodes[i][1],
          nodes[i + 1][0], nodes[i + 1][1])
        if d < min_seg_dist:
          min_seg_dist = d

      # Record the nearest distance per ref (a ref spans many way segments;
      # keep the closest). Feeds the caller's held-way divergence check.
      ref = way[5]
      if ref:
        prev = ref_distances.get(ref)
        if prev is None or min_seg_dist < prev:
          ref_distances[ref] = min_seg_dist

      if min_seg_dist < best_dist:
        best_dist = min_seg_dist
        best_way = way

    if best_way is None:
      return None

    _, _, _, _, _, ref, name, speed, speed_fwd, lanes, highway_type = best_way
    if speed <= 0:
      speed = speed_fwd

    # Road context: G = national expressway, S1-S99 = provincial expressway.
    # S100+ are provincial general roads (普通省道), not controlled-access.
    is_freeway = bool(ref and _is_expressway_ref(ref))

    return {
      'wayRef': ref,
      'wayName': name,
      'speedLimit': speed,  # m/s
      'lanes': lanes,
      'roadContext': 0 if is_freeway else 1,  # 0=freeway, 1=city
      'roadName': name,
      'highwayType': highway_type,
      'distance': best_dist,
      'refDistances': ref_distances,
    }

  def exit_context(self, lat: float, lon: float, bearing_deg: float) -> tuple[list, tuple | None]:
    """(ramps, way) for the exit rule, from the tile in memory. Never blocks, never raises.

    ramps: sorted [(ahead_m, side_m)] of the starts of the *_link ways ahead (side: right is positive).
    way:   (highway class, name or ref, distance_m) of the nearest way along the heading, or None.
    ([], None) without a tile, while it loads, or on any error."""
    try:
      return self._exit_context(lat, lon, bearing_deg)
    except Exception:
      return [], None

  def _exit_context(self, lat, lon, bearing_deg):
    if self.schema is None or not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(bearing_deg)):
      return [], None
    ways = self._get_tile(_hw_tile_path(lat, lon))
    if ways is None:
      return [], None
    m_per_lon = LAT_DEG_TO_M * math.cos(math.radians(lat))
    box_lat, box_lon = CONTEXT_BOX_M / LAT_DEG_TO_M, CONTEXT_BOX_M / m_per_lon
    sin_h, cos_h = math.sin(math.radians(bearing_deg)), math.cos(math.radians(bearing_deg))
    lat0, lat1, lon0, lon1 = lat - box_lat, lat + box_lat, lon - box_lon, lon + box_lon

    ramps, best, best_dist = [], None, WAY_MAX_M
    for way in [w for w in ways if w[0] < lat1 and w[1] > lat0 and w[2] < lon1 and w[3] > lon0]:
      nodes = []            # (ahead, right) of the car in metres
      for node_lon, node_lat in way[4]:
        east, north = (node_lon - lon) * m_per_lon, (node_lat - lat) * LAT_DEG_TO_M
        nodes.append((east * sin_h + north * cos_h, east * cos_h - north * sin_h))
      is_first = True
      for (a0, r0), (a1, r1) in zip(nodes, nodes[1:]):
        da, dr = a1 - a0, r1 - r0
        length = math.hypot(da, dr)
        if length == 0.0:
          continue
        if is_first and way[10].endswith('_link') and -RAMP_BEHIND_M <= a0 <= RAMP_AHEAD_M and da > RAMP_COS * length:
          ramps.append((a0, r0))
        is_first = False
        if da >= WAY_COS * length:
          t = min(max(-(a0 * da + r0 * dr) / (length * length), 0.0), 1.0)
          dist = math.hypot(a0 + t * da, r0 + t * dr)
          if dist < best_dist:
            best, best_dist = way, dist
    return sorted(ramps), (best[10], best[6] or best[5], best_dist) if best is not None else None
