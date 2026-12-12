#!/usr/bin/env python3
"""Generate offline_hw OSM tiles with highway classification.

Builds 0.25° tiles in the same capnp format and directory layout as pfeiferj's
mapd offline tiles (see osm_reader.capnp), plus the highwayType field that the
pfeifer tile server does not provide. These tiles (osm/offline_hw) are the only
tile set speedlimitd reads (pfeifer's set was dropped 2026-12-11).

Memory: the whole of China (7.3 M ways, 95 M nodes) needs ~20 GB if every way is
held as Python tuples. So the default path is two-pass and area by area:
  pass 1  stream each drivable way into a compact binary spill file per 2°x2°
          cell (a way touching several cells is written to each of them);
  pass 2  free the node-location index, then for each cell load its ways, bin
          them into 0.25° tiles, write the tiles, free.
The output is byte-identical to the old all-in-memory path
(generate_tiles_inmemory, kept for the equivalence test).

Usage (on a PC):
  # Get an extract, e.g. https://download.geofabrik.de/asia/china-latest.osm.pbf
  python generate_hw_tiles.py --pbf china-latest.osm.pbf \
      --bbox 30.6,120.8,32.0,122.2 --out ./offline_hw [--work-dir /big/disk]
  rsync -r ./offline_hw/ device:/data/media/0/osm/offline_hw/

--work-dir holds the temporary spill files (about 2-3 GB for all of China);
it defaults to a system temp dir. The spill files are always removed.

Requires: pip install osmium capnp
"""
import argparse
import math
import os
import re
import shutil
import struct
import sys
import tempfile
from array import array

TILE_SIZE = 0.25

SCHEMA_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'osm_reader.capnp')

# highway=* values a car can drive on. Everything else (footway, cycleway,
# track, construction, ...) is dropped to keep tiles small.
DRIVABLE_HIGHWAYS = {
  'motorway', 'trunk', 'primary', 'secondary', 'tertiary',
  'unclassified', 'residential', 'living_street', 'service',
  'motorway_link', 'trunk_link', 'primary_link', 'secondary_link', 'tertiary_link',
}


def is_drivable_highway(highway: str) -> bool:
  return highway in DRIVABLE_HIGHWAYS


def parse_maxspeed(value) -> float:
  """Parse an OSM maxspeed tag to m/s. Returns 0.0 if unparseable.

  speedlimitd consumes this value as its base inference when the OSM Data
  Integration toggle is on.
  """
  if not value:
    return 0.0
  m = re.match(r'^\s*(\d+)', str(value))
  if not m:
    return 0.0
  kph = int(m.group(1))
  if 'mph' in str(value):
    kph = kph * 1.609344
  return kph / 3.6


def parse_maxspeed_lanes(value) -> float:
  """Collapse an OSM maxspeed:lanes (or maxspeed:lanes:forward) tag to m/s.

  These tags carry one entry per lane, pipe-separated and left-to-right
  across the carriageway, e.g. '100|80|80|80'; an entry may be empty when a
  lane's limit isn't individually specified, e.g. '100||80'. Each non-empty
  entry is parsed with parse_maxspeed (so unit handling/formats stay
  identical to the scalar tag) and the result collapses to the MAXIMUM
  parsed value, deliberately not the minimum: the rest of speedlimitd's
  OSM path already targets the mainline limit (the G/S expressway table
  returns 100-120 for a motorway), so collapsing to the slowest lane would
  make the OSM path read MORE conservative than the vision fallback it
  replaces — the displayed limit would visibly drop the moment OSM data
  appeared, which reads as a regression, not a safety feature. A
  '100|80|80|80' gantry posts a road limit of 100 with lower limits on the
  slower lanes; that headline mainline number is what the sign should show,
  and holding the car at 80 in the fast lane while traffic flows at 100 is
  itself a hazard, not a neutral conservative choice.

  Accepted tradeoff: the returned value can exceed the limit of the specific
  lane the car actually occupies (speedlimitd has no notion of which lane
  that is). This is bounded downstream by the driver confirm tap, the
  curvature/lateral-accel safety caps, and gas override — it is not left
  unchecked. Returns 0.0 if no entry is parseable.
  """
  if not value:
    return 0.0
  speeds = [s for s in (parse_maxspeed(part.strip()) for part in str(value).split('|')) if s]
  return max(speeds) if speeds else 0.0


def resolve_way_maxspeed(tags) -> float:
  """Resolve a way's posted speed limit from its OSM tags, in m/s.

  Prefers the scalar `maxspeed` tag. Falls back to the per-lane
  `maxspeed:lanes` tag when the scalar is absent or unparseable (0.0), and to
  `maxspeed:lanes:forward` when `maxspeed:lanes` itself is absent — one-way
  carriageways commonly carry only the forward variant. See
  parse_maxspeed_lanes for why the per-lane fallback collapses to the
  maximum (mainline) lane value. Returns 0.0 when nothing is parseable.
  """
  scalar = parse_maxspeed(tags.get('maxspeed'))
  if scalar:
    return scalar
  lanes_value = tags.get('maxspeed:lanes') or tags.get('maxspeed:lanes:forward')
  return parse_maxspeed_lanes(lanes_value)


def _tile_key(lat: float, lon: float) -> tuple[float, float]:
  return (math.floor(lat / TILE_SIZE) * TILE_SIZE,
          math.floor(lon / TILE_SIZE) * TILE_SIZE)


CELL_SIZE = 2  # degrees; tile dirs are {lat2}/{lon2}, one spill file per cell


def _cell_of(tile_lat: float, tile_lon: float) -> tuple[int, int]:
  """The 2°x2° cell (= output directory) a 0.25° tile belongs to."""
  return (int(math.floor(tile_lat / CELL_SIZE) * CELL_SIZE),
          int(math.floor(tile_lon / CELL_SIZE) * CELL_SIZE))


def _way_bounds(way: dict) -> tuple[float, float, float, float]:
  nodes = way['nodes']
  lats = [n[0] for n in nodes]
  lons = [n[1] for n in nodes]
  return min(lats), max(lats), min(lons), max(lons)


def cells_of_way(way: dict) -> list[tuple[int, int]]:
  """Every 2° cell holding at least one 0.25° tile the way is binned into.

  A tile is binned whenever its start lat/lon is <= the way's max, so a way
  whose max lat is exactly on a cell border still belongs to the next cell.
  """
  min_lat, max_lat, min_lon, max_lon = _way_bounds(way)
  lat_lo, lon_lo = _cell_of(min_lat, min_lon)
  lat_hi, lon_hi = _cell_of(max_lat, max_lon)
  return [(la, lo)
          for la in range(lat_lo, lat_hi + 1, CELL_SIZE)
          for lo in range(lon_lo, lon_hi + 1, CELL_SIZE)]


def bin_ways_into_tiles(ways: list[dict], bbox: tuple | None = None,
                        cell: tuple[int, int] | None = None) -> dict:
  """Assign each way to every 0.25° tile its bounding box touches.

  ways: [{name, ref, highway, maxspeed (m/s), lanes, oneway, nodes: [(lat, lon)]}]
  bbox: optional (min_lat, min_lon, max_lat, max_lon) filter — ways entirely
        outside are dropped.
  cell: optional (lat2, lon2) 2° cell; only tiles inside that cell are produced
        (used by the per-cell spill path; each tile belongs to exactly one cell,
        so no way lands in a tile twice).
  Returns {(tile_min_lat, tile_min_lon): [way, ...]}.
  """
  tiles: dict[tuple[float, float], list[dict]] = {}
  if cell is None:
    lat_top = lon_top = math.inf
  else:
    lat_top, lon_top = cell[0] + CELL_SIZE, cell[1] + CELL_SIZE
  for way in ways:
    nodes = way['nodes']
    if len(nodes) < 2:
      continue
    min_lat = min(n[0] for n in nodes)
    max_lat = max(n[0] for n in nodes)
    min_lon = min(n[1] for n in nodes)
    max_lon = max(n[1] for n in nodes)

    if bbox is not None:
      b_min_lat, b_min_lon, b_max_lat, b_max_lon = bbox
      if max_lat < b_min_lat or min_lat > b_max_lat or max_lon < b_min_lon or min_lon > b_max_lon:
        continue

    lat0, _ = _tile_key(min_lat, min_lon)
    lon0 = _tile_key(0, min_lon)[1]
    if cell is not None:
      lat0 = max(lat0, cell[0])
      lon0 = max(lon0, cell[1])
    lat = lat0
    while lat <= max_lat and lat < lat_top:
      lon = lon0
      while lon <= max_lon and lon < lon_top:
        tiles.setdefault((round(lat, 6), round(lon, 6)), []).append(way)
        lon += TILE_SIZE
      lat += TILE_SIZE
  return tiles


_schema = None


def _load_schema():
  global _schema
  if _schema is None:
    import capnp
    capnp.remove_import_hook()
    _schema = capnp.load(os.path.abspath(SCHEMA_PATH))
  return _schema


def write_tiles(tiles: dict, out_dir: str) -> int:
  """Write binned ways as packed capnp Offline files in mapd's dir layout.

  Layout: {out_dir}/{even_lat}/{even_lon}/{min_lat}_{min_lon}_{max_lat}_{max_lon}
  Returns number of tile files written.
  """
  schema = _load_schema()

  written = 0
  for (tile_lat, tile_lon), ways in tiles.items():
    offline = schema.Offline.new_message()
    offline.minLat = tile_lat
    offline.minLon = tile_lon
    offline.maxLat = tile_lat + TILE_SIZE
    offline.maxLon = tile_lon + TILE_SIZE
    way_list = offline.init('ways', len(ways))
    for i, w in enumerate(ways):
      way = way_list[i]
      way.name = w.get('name', '')
      way.ref = w.get('ref', '')
      way.maxSpeed = w.get('maxspeed', 0.0)
      way.lanes = max(0, min(w.get('lanes', 0), 255))  # OSM has junk like lanes=-1
      way.oneWay = bool(w.get('oneway', False))
      way.highwayType = w.get('highway', '')
      nodes = w['nodes']
      way.minLat = min(n[0] for n in nodes)
      way.maxLat = max(n[0] for n in nodes)
      way.minLon = min(n[1] for n in nodes)
      way.maxLon = max(n[1] for n in nodes)
      node_list = way.init('nodes', len(nodes))
      for j, (lat, lon) in enumerate(nodes):
        node_list[j].latitude = lat
        node_list[j].longitude = lon

    lat_dir = str(int(math.floor(tile_lat / 2) * 2))
    lon_dir = str(int(math.floor(tile_lon / 2) * 2))
    fname = f"{tile_lat:.6f}_{tile_lon:.6f}_{tile_lat + TILE_SIZE:.6f}_{tile_lon + TILE_SIZE:.6f}"
    path = os.path.join(out_dir, lat_dir, lon_dir, fname)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'wb') as f:
      f.write(offline.to_bytes_packed())
    written += 1
  return written


def scan_pbf_ways(pbf_path: str, sink, bbox: tuple | None = None) -> None:
  """Call sink(way_dict) for each drivable highway way (with node locations), in pbf order."""
  import osmium

  class Handler(osmium.SimpleHandler):
    def way(self, w):
      highway = w.tags.get('highway', '')
      if not is_drivable_highway(highway):
        return
      nodes = []
      for n in w.nodes:
        if not n.location.valid():
          continue
        nodes.append((n.location.lat, n.location.lon))
      if len(nodes) < 2:
        return
      if bbox is not None:
        b_min_lat, b_min_lon, b_max_lat, b_max_lon = bbox
        if (max(n[0] for n in nodes) < b_min_lat or min(n[0] for n in nodes) > b_max_lat or
            max(n[1] for n in nodes) < b_min_lon or min(n[1] for n in nodes) > b_max_lon):
          return
      try:
        lanes = int(w.tags.get('lanes', '0'))
      except ValueError:
        lanes = 0
      sink({
        'name': w.tags.get('name', ''),
        'ref': w.tags.get('ref', ''),
        'highway': highway,
        'maxspeed': resolve_way_maxspeed(w.tags),
        'lanes': lanes,
        'oneway': w.tags.get('oneway', '') in ('yes', '1', 'true'),
        'nodes': nodes,
      })

  Handler().apply_file(pbf_path, locations=True)


def extract_ways_from_pbf(pbf_path: str, bbox: tuple | None = None) -> list[dict]:
  """Read drivable highway ways (with node locations) from an OSM .pbf, all in RAM."""
  ways: list[dict] = []
  scan_pbf_ways(pbf_path, ways.append, bbox)
  return ways


# --- per-cell spill files ---------------------------------------------------
# Record: <maxspeed f64, lanes u8, oneway u8, len(name) u32, len(ref) u32,
#          len(highway) u32, n_nodes u32> + name + ref + highway (utf-8)
#          + n_nodes*(lat f64, lon f64) native-endian (temp files, same machine).
_HDR = struct.Struct('<dBBIIII')
SPILL_FLUSH_BYTES = 64 << 20


def pack_way(way: dict) -> bytes:
  name = way.get('name', '').encode('utf-8')
  ref = way.get('ref', '').encode('utf-8')
  hw = way.get('highway', '').encode('utf-8')
  nodes = way['nodes']
  coords = array('d')
  for lat, lon in nodes:
    coords.append(lat)
    coords.append(lon)
  lanes = max(0, min(way.get('lanes', 0), 255))  # write_tiles clamps the same way
  return b''.join((
    _HDR.pack(way.get('maxspeed', 0.0), lanes, 1 if way.get('oneway') else 0,
              len(name), len(ref), len(hw), len(nodes)),
    name, ref, hw, coords.tobytes()))


def unpack_ways(buf: bytes) -> list[dict]:
  ways = []
  off = 0
  end = len(buf)
  while off < end:
    maxspeed, lanes, oneway, ln, lr, lh, n = _HDR.unpack_from(buf, off)
    off += _HDR.size
    name = buf[off:off + ln].decode('utf-8')
    off += ln
    ref = buf[off:off + lr].decode('utf-8')
    off += lr
    hw = buf[off:off + lh].decode('utf-8')
    off += lh
    coords = array('d')
    coords.frombytes(buf[off:off + 16 * n])
    off += 16 * n
    ways.append({'name': name, 'ref': ref, 'highway': hw, 'maxspeed': maxspeed,
                 'lanes': lanes, 'oneway': bool(oneway),
                 'nodes': list(zip(coords[0::2], coords[1::2]))})
  return ways


def _spill_path(spill_dir: str, cell: tuple[int, int]) -> str:
  return os.path.join(spill_dir, f'{cell[0]}_{cell[1]}.bin')


def spill_pbf_ways(pbf_path: str, spill_dir: str, bbox: tuple | None = None) -> list[tuple[int, int]]:
  """Pass 1: stream drivable ways into one spill file per 2° cell, in pbf order.

  Returns the cells that received ways. RAM held is just a small write buffer.
  """
  bufs: dict[tuple[int, int], bytearray] = {}
  state = {'bytes': 0}
  seen: set[tuple[int, int]] = set()

  def flush():
    for cell, buf in bufs.items():
      if buf:
        with open(_spill_path(spill_dir, cell), 'ab') as f:
          f.write(buf)
        buf.clear()
    state['bytes'] = 0

  def sink(way):
    rec = pack_way(way)
    for cell in cells_of_way(way):
      bufs.setdefault(cell, bytearray()).extend(rec)
      seen.add(cell)
      state['bytes'] += len(rec)
    if state['bytes'] >= SPILL_FLUSH_BYTES:
      flush()

  scan_pbf_ways(pbf_path, sink, bbox)
  flush()
  return sorted(seen)


def generate_tiles_inmemory(pbf_path: str, out_dir: str, bbox: tuple | None = None) -> int:
  """The original single-pass path: every way held in RAM (~20 GB for China)."""
  ways = extract_ways_from_pbf(pbf_path, bbox=bbox)
  print(f'{len(ways)} drivable ways', file=sys.stderr)
  tiles = bin_ways_into_tiles(ways, bbox=bbox)
  return write_tiles(tiles, out_dir)


def generate_tiles_spilled(pbf_path: str, out_dir: str, work_dir: str | None = None,
                           bbox: tuple | None = None) -> int:
  """Two-pass, area-by-area generation; output identical to generate_tiles_inmemory."""
  import gc

  if work_dir:
    os.makedirs(work_dir, exist_ok=True)
  spill_dir = tempfile.mkdtemp(prefix='hw_spill_', dir=work_dir or None)
  try:
    cells = spill_pbf_ways(pbf_path, spill_dir, bbox=bbox)
    gc.collect()  # the node-location index is gone; give the memory back
    print(f'spilled to {len(cells)} cells', file=sys.stderr)
    written = 0
    for cell in cells:
      path = _spill_path(spill_dir, cell)
      with open(path, 'rb') as f:
        buf = f.read()
      os.unlink(path)  # keep peak spill disk down
      ways = unpack_ways(buf)
      del buf
      tiles = bin_ways_into_tiles(ways, bbox=bbox, cell=cell)
      n = write_tiles(tiles, out_dir)
      written += n
      print(f'cell {cell[0]},{cell[1]}: {len(ways)} ways -> {n} tiles', file=sys.stderr)
      del ways, tiles
      gc.collect()
    return written
  finally:
    shutil.rmtree(spill_dir, ignore_errors=True)


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('--pbf', required=True, help='OSM extract (.osm.pbf), e.g. from Geofabrik')
  ap.add_argument('--out', required=True, help='output tile dir (rsync to device osm/offline_hw)')
  ap.add_argument('--bbox', help='min_lat,min_lon,max_lat,max_lon filter (default: whole extract)')
  ap.add_argument('--work-dir', help='parent dir for temporary spill files (default: system temp)')
  args = ap.parse_args()

  bbox = None
  if args.bbox:
    parts = [float(x) for x in args.bbox.split(',')]
    if len(parts) != 4:
      ap.error('--bbox needs min_lat,min_lon,max_lat,max_lon')
    bbox = tuple(parts)

  print(f'reading {args.pbf}...', file=sys.stderr)
  n = generate_tiles_spilled(args.pbf, args.out, work_dir=args.work_dir, bbox=bbox)
  print(f'wrote {n} tiles to {args.out}', file=sys.stderr)


if __name__ == '__main__':
  main()
