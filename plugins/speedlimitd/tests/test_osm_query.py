"""Tests for osm_query — tile reading, way matching, highwayType support."""
import math
import os
import sys
import time
import importlib

import pytest

capnp = pytest.importorskip('capnp')

PKG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
SCHEMA_PATH = os.path.join(PKG_DIR, 'osm_reader.capnp')


@pytest.fixture
def osm_query(monkeypatch, tmp_path):
  """Import osm_query with MEDIA_DIR pointed at tmp_path."""
  monkeypatch.setenv('MEDIA_DIR', str(tmp_path))
  for mod in ('config', 'osm_query'):
    sys.modules.pop(mod, None)
  for p in (PKG_DIR, os.path.join(PKG_DIR, '..')):
    if p not in sys.path:
      sys.path.insert(0, p)
  import osm_query as mod
  importlib.reload(mod)
  return mod


def _write_tile(schema, path, ways):
  """Write a packed Offline tile file with the given way dicts."""
  offline = schema.Offline.new_message()
  way_list = offline.init('ways', len(ways))
  for i, w in enumerate(ways):
    way = way_list[i]
    way.name = w.get('name', '')
    way.ref = w.get('ref', '')
    way.maxSpeed = w.get('maxSpeed', 0.0)
    nodes = w['nodes']
    lats = [n[0] for n in nodes]
    lons = [n[1] for n in nodes]
    way.minLat, way.maxLat = min(lats), max(lats)
    way.minLon, way.maxLon = min(lons), max(lons)
    node_list = way.init('nodes', len(nodes))
    for j, (lat, lon) in enumerate(nodes):
      node_list[j].latitude = lat
      node_list[j].longitude = lon
    if 'highwayType' in w:
      way.highwayType = w['highwayType']
  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path, 'wb') as f:
    f.write(offline.to_bytes_packed())


class TestHighwayType:
  LAT, LON = 31.3137, 121.5395

  def _make_reader_with_tile(self, osm_query, ways):
    reader = osm_query.OsmTileReader()
    path = osm_query._hw_tile_path(self.LAT, self.LON)
    _write_tile(reader.schema, path, ways)
    return reader

  def _query_when_loaded(self, reader, lat, lon):
    # First query kicks off the background tile load; poll until loaded
    for _ in range(100):
      result = reader.query(lat, lon)
      if result is not None:
        return result
      time.sleep(0.02)
    return None

  def test_query_returns_highway_type(self, osm_query):
    reader = self._make_reader_with_tile(osm_query, [{
      'name': '白城路',
      'highwayType': 'tertiary',
      'nodes': [(31.3136, 121.5394), (31.3202, 121.5394)],
    }])
    result = self._query_when_loaded(reader, self.LAT, self.LON)
    assert result is not None
    assert result['roadName'] == '白城路'
    assert result['highwayType'] == 'tertiary'

  def test_old_tile_without_field_reads_empty(self, osm_query):
    # Simulates a tile written before highwayType existed
    reader = self._make_reader_with_tile(osm_query, [{
      'name': '白城路',
      'nodes': [(31.3136, 121.5394), (31.3202, 121.5394)],
    }])
    result = self._query_when_loaded(reader, self.LAT, self.LON)
    assert result is not None
    assert result['highwayType'] == ''


class TestHwTileDir:
  """offline_hw is the only tile source; pfeifer's offline/ dir is ignored."""
  LAT, LON = 31.3137, 121.5395
  WAY = {'nodes': [(31.3136, 121.5394), (31.3202, 121.5394)]}

  def _poll(self, reader):
    result = None
    for _ in range(100):
      result = reader.query(self.LAT, self.LON)
      if result is not None:
        break
      time.sleep(0.02)
    return result

  def test_hw_tile_used(self, osm_query):
    reader = osm_query.OsmTileReader()
    _write_tile(reader.schema, osm_query._hw_tile_path(self.LAT, self.LON),
                [{'name': 'new', 'highwayType': 'tertiary', **self.WAY}])
    result = self._poll(reader)
    assert result is not None
    assert result['roadName'] == 'new'
    assert result['highwayType'] == 'tertiary'
    assert reader.tile_missing is False

  def test_pfeifer_only_is_missing(self, osm_query, tmp_path):
    reader = osm_query.OsmTileReader()
    # A tile exists only in the legacy pfeifer dir (<media>/0/osm/offline).
    legacy = os.path.join(str(tmp_path), '0/osm/offline',
                          os.path.relpath(osm_query._hw_tile_path(self.LAT, self.LON),
                                          osm_query.HW_TILE_DIR))
    _write_tile(reader.schema, legacy, [{'name': 'old', **self.WAY}])
    assert os.path.exists(legacy)
    assert reader.query(self.LAT, self.LON) is None
    assert reader.tile_missing is True
    time.sleep(0.2)  # nothing may have been queued to load from offline/
    assert reader.query(self.LAT, self.LON) is None
    assert reader.tile_missing is True

  def test_pfeifer_helpers_removed(self, osm_query):
    assert not hasattr(osm_query, 'TILE_DIR')
    assert not hasattr(osm_query, '_tile_path')


class TestRefDistances:
  """refDistances producer (route 3de seg 19). Feeds the caller's margin-rule
  G/S hold release: {ref: nearest 2D polyline distance} over every ref-carrying
  bbox-passing way — a superset of the single nearest-match, so a held
  expressway ref 30-50 m off is still present with its true distance."""
  LAT, LON = 31.3137, 121.5395

  def _reader(self, osm_query, ways):
    reader = osm_query.OsmTileReader()
    _write_tile(reader.schema, osm_query._hw_tile_path(self.LAT, self.LON), ways)
    return reader

  def _query_loaded(self, reader, lat, lon):
    for _ in range(100):
      r = reader.query(lat, lon)
      if r is not None:
        return r
      time.sleep(0.02)
    return None

  def test_min_over_same_ref_segments(self, osm_query):
    # Two ways sharing ref 'S1' at different distances: the producer records the
    # MINIMUM (nearest) per ref. Min-over-segments is conservative-only (review
    # F2): it can only make the held way look CLOSER, never farther, so at worst
    # it SUPPRESSES a margin-release — a held way is never falsely declared
    # "gone" and the 100/120 hold is never dropped on bad distance data.
    near = {'ref': 'S1', 'nodes': [(31.3136, 121.5394), (31.3202, 121.5394)]}  # ~9.5 m
    far = {'ref': 'S1', 'nodes': [(31.3136, 121.5390), (31.3202, 121.5390)]}   # ~47 m
    reader = self._reader(osm_query, [far, near])                 # far listed first
    r = self._query_loaded(reader, self.LAT, self.LON)
    assert r is not None
    rd = r['refDistances']
    assert 'S1' in rd
    assert rd['S1'] == pytest.approx(9.46, abs=1.0)               # the NEAR (min)
    assert rd['S1'] < 20.0                                        # not the ~47 m one

  def test_ref_carrying_way_at_30_to_50m_present_with_true_distance(self, osm_query):
    # A ref-carrying way ~40 m off is PRESENT with its true distance (superset
    # semantics — not dropped because it isn't the single nearest match), so a
    # held expressway that far off is guarded, not mistaken for absent.
    way = {'ref': 'S1', 'nodes': [(31.3136, 121.539077), (31.3202, 121.539077)]}  # ~40 m
    reader = self._reader(osm_query, [way])
    r = self._query_loaded(reader, self.LAT, self.LON)
    assert r is not None
    assert r['refDistances']['S1'] == pytest.approx(40.0, abs=3.0)

  def test_refless_way_omitted_from_ref_distances(self, osm_query):
    # Ways with no ref carry no lookup key — they are omitted from refDistances
    # (the caller keys strictly by the held expressway ref).
    way = {'name': '白城路', 'nodes': [(31.3136, 121.5394), (31.3202, 121.5394)]}
    reader = self._reader(osm_query, [way])
    r = self._query_loaded(reader, self.LAT, self.LON)
    assert r is not None
    assert r['refDistances'] == {}


class TestTileMissing:
  """OsmTileReader.tile_missing — missing-tiles signal for the UI warning."""

  def test_no_tile_file_sets_flag(self, osm_query):
    reader = osm_query.OsmTileReader()
    assert reader.tile_missing is False  # init default
    assert reader.query(31.0, 121.0) is None
    assert reader.tile_missing is True

  def test_present_tile_clears_flag_even_while_loading(self, osm_query):
    reader = osm_query.OsmTileReader()
    path = osm_query._hw_tile_path(31.0, 121.0)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    _write_tile(reader.schema, path, [
      {'name': 'Test Rd', 'maxSpeed': 22.2,
       'nodes': [(30.999, 120.999), (31.001, 121.001)]},
    ])
    # First query kicks off a background load — result may be None, but the
    # tile file EXISTS, so tile_missing must be False.
    reader.query(31.0, 121.0)
    assert reader.tile_missing is False

  def test_flag_recovers_after_tile_appears(self, osm_query):
    reader = osm_query.OsmTileReader()
    reader.query(31.0, 121.0)
    assert reader.tile_missing is True
    path = osm_query._hw_tile_path(31.0, 121.0)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    _write_tile(reader.schema, path, [
      {'name': 'Test Rd', 'maxSpeed': 22.2,
       'nodes': [(30.999, 120.999), (31.001, 121.001)]},
    ])
    reader.query(31.0, 121.0)
    assert reader.tile_missing is False


class TestExitContext:
  """OsmTileReader.exit_context: the ramp starts ahead and the way under the car, in the car's frame."""
  LAT, LON = 31.30, 121.60
  EAST = 90.0

  def _nodes(self, *points, lat=None, bearing=None):
    """[(ahead m, right m), ...] in the car's frame -> [(lat, lon), ...]."""
    lat, h = lat or self.LAT, math.radians(self.EAST if bearing is None else bearing)
    ky, kx = 111_320.0, 111_320.0 * math.cos(math.radians(lat))
    out = []
    for f, r in points:
      east, north = f * math.sin(h) + r * math.cos(h), f * math.cos(h) - r * math.sin(h)
      out.append((lat + north / ky, self.LON + east / kx))
    return out

  def _reader(self, osm_query, ways, lat=None):
    reader = osm_query.OsmTileReader()
    path = osm_query._hw_tile_path(lat or self.LAT, self.LON)
    _write_tile(reader.schema, path, ways)
    reader._load_tile_bg(path)
    return reader

  def _way(self, *points, kind='trunk', bearing=None, lat=None, **kw):
    return {'highwayType': kind, 'nodes': self._nodes(*points, bearing=bearing, lat=lat), **kw}

  def _ctx(self, osm_query, *ways, bearing=None):
    return self._reader(osm_query, ways).exit_context(self.LAT, self.LON, self.EAST if bearing is None else bearing)

  # --- ramps ------------------------------------------------------------------

  def test_ramp_ahead(self, osm_query):
    ramps, way = self._ctx(osm_query, self._way((-300, 2), (600, 2), name='外环高速', ref='S20'),
                           self._way((200, 6), (300, 25), (400, 80), kind='motorway_link'))
    assert len(ramps) == 1 and ramps[0] == pytest.approx((200, 6), abs=0.5)
    assert way[:2] == ('trunk', '外环高速') and way[2] == pytest.approx(2.0, abs=0.1)

  @pytest.mark.parametrize('bearing', [0, 37, 90, 135, 180, 270, 359.9])
  def test_ahead_and_side_hold_for_every_heading(self, osm_query, bearing):
    ramps, way = self._ctx(osm_query, self._way((150, 8), (250, 20), kind='trunk_link', bearing=bearing),
                           self._way((-50, -3), (300, -3), name='A', bearing=bearing), bearing=bearing)
    assert ramps == [pytest.approx((150, 8), abs=0.5)]
    assert way[1] == 'A' and way[2] == pytest.approx(3.0, abs=0.1)

  @pytest.mark.parametrize('ahead,seen', [(-45, False), (-35, True), (0, True), (395, True), (405, False)])
  def test_ramp_range(self, osm_query, ahead, seen):
    ramps, _ = self._ctx(osm_query, self._way((ahead, 5), (ahead + 80, 10), kind='trunk_link'))
    assert bool(ramps) is seen

  def test_ramp_beside_is_listed_with_its_side(self, osm_query):
    """The sideways limit is the rule's, not the reader's."""
    ramps, _ = self._ctx(osm_query, self._way((100, 30), (200, 40), kind='trunk_link'),
                         self._way((120, -30), (200, -40), kind='trunk_link'))
    assert ramps == [pytest.approx((100, 30), abs=0.5), pytest.approx((120, -30), abs=0.5)]

  def test_ramp_in_the_opposite_direction_is_not_a_ramp_ahead(self, osm_query):
    """The end of an on-ramp of the other carriageway, or an entry ramp drawn towards the car."""
    assert self._ctx(osm_query, self._way((200, 6), (100, 6), kind='trunk_link'))[0] == []

  @pytest.mark.parametrize('side,seen', [(90, True), (110, False)])
  def test_first_segment_within_45_degrees(self, osm_query, side, seen):
    ramps, _ = self._ctx(osm_query, self._way((200, 0), (300, side), (400, side), kind='trunk_link'))
    assert bool(ramps) is seen

  def test_only_link_ways_are_ramps(self, osm_query):
    assert self._ctx(osm_query, self._way((200, 5), (300, 20), kind='primary'))[0] == []

  def test_ramps_are_sorted(self, osm_query):
    ramps, _ = self._ctx(osm_query, *[self._way((f, 5), (f + 60, 10), kind='trunk_link') for f in (300, 80, 190)])
    assert [round(f) for f, _ in ramps] == [80, 190, 300]

  def test_a_doubled_first_node_does_not_hide_the_ramp(self, osm_query):
    ramps, _ = self._ctx(osm_query, self._way((200, 5), (200, 5), (300, 20), kind='trunk_link'))
    assert len(ramps) == 1

  # --- the way under the car ----------------------------------------------------

  def test_on_a_ramp_parallel_to_the_main_road(self, osm_query):
    _, way = self._ctx(osm_query, self._way((-300, -12), (600, -12), kind='motorway', name='外环高速'),
                       self._way((-60, 1), (200, 3), kind='motorway_link'))
    assert way[0] == 'motorway_link' and way[1] == '' and way[2] < 3

  def test_the_way_needs_a_segment_along_the_heading(self, osm_query):
    """A crossing road right under the car (viaduct over a street) and an opposite one are not the way."""
    ways = (self._way((0, -200), (0, 200), kind='primary', name='cross'),
            self._way((200, 1), (-200, 1), kind='trunk', name='opposite'),
            self._way((-200, 20), (200, 20), kind='trunk', name='along'))
    assert self._ctx(osm_query, *ways)[1][1] == 'along'
    assert self._ctx(osm_query, *ways[:2])[1] is None

  def test_the_way_is_named_by_its_ref_without_a_name(self, osm_query):
    assert self._ctx(osm_query, self._way((-50, 0), (50, 0), ref='S20'))[1][1] == 'S20'

  def test_a_far_way_is_no_match(self, osm_query):
    assert self._ctx(osm_query, self._way((-100, 95), (300, 95)))[1] is not None
    assert self._ctx(osm_query, self._way((-100, 105), (300, 105)))[1] is None

  def test_metres_hold_far_from_shanghai(self, osm_query):
    lat = 45.80      # Harbin
    way = self._way((200, 9), (300, 20), kind='trunk_link', lat=lat)
    ramps, _ = self._reader(osm_query, [way], lat=lat).exit_context(lat, self.LON, self.EAST)
    assert ramps == [pytest.approx((200, 9), abs=0.5)]

  # --- nothing known ---------------------------------------------------------------

  def test_no_tile(self, osm_query):
    reader = osm_query.OsmTileReader()
    assert reader.exit_context(self.LAT, self.LON, self.EAST) == ([], None)

  def test_tile_still_loading(self, osm_query, monkeypatch):
    reader = osm_query.OsmTileReader()
    path = osm_query._hw_tile_path(self.LAT, self.LON)
    _write_tile(reader.schema, path, [self._way((200, 6), (300, 25), kind='trunk_link')])
    monkeypatch.setattr(reader, '_load_tile_bg', lambda p: None)
    assert reader.exit_context(self.LAT, self.LON, self.EAST) == ([], None)

  def test_no_capnp(self, osm_query):
    reader = self._reader(osm_query, [self._way((200, 6), (300, 25), kind='trunk_link')])
    reader.schema = None
    assert reader.exit_context(self.LAT, self.LON, self.EAST) == ([], None)

  def test_a_one_node_way_is_skipped(self, osm_query):
    reader = self._reader(osm_query, [self._way((200, 6), (300, 25), kind='trunk_link')])
    path = osm_query._hw_tile_path(self.LAT, self.LON)
    good, one = reader._tile_cache[path][0], (self.LAT, self.LAT, self.LON, self.LON, [(self.LON, self.LAT)], '', '', 0, 0, 0, 'trunk_link')
    reader._tile_cache[path] = ([one, *good, one], time.monotonic())
    ramps, way = reader.exit_context(self.LAT, self.LON, self.EAST)
    assert len(ramps) == 1 and way is None

  @pytest.mark.parametrize('bad', [float('nan'), float('inf'), None])
  @pytest.mark.parametrize('arg', [0, 1, 2])
  def test_unusable_position_or_bearing(self, osm_query, arg, bad):
    reader = self._reader(osm_query, [self._way((200, 6), (300, 25), kind='trunk_link'), self._way((-50, 0), (50, 0))])
    args = [self.LAT, self.LON, self.EAST]
    assert reader.exit_context(*args) != ([], None)
    args[arg] = bad
    assert reader.exit_context(*args) == ([], None)

  def test_a_broken_tile_is_nothing(self, osm_query):
    reader = self._reader(osm_query, [])
    reader._tile_cache[osm_query._hw_tile_path(self.LAT, self.LON)] = ([('junk',)], time.monotonic())
    assert reader.exit_context(self.LAT, self.LON, self.EAST) == ([], None)

  def test_the_missing_tile_warning_stays_with_query(self, osm_query):
    """tile_missing drives the Driving-panel warning; only query() writes it."""
    reader = osm_query.OsmTileReader()
    reader.exit_context(self.LAT, self.LON, self.EAST)
    assert reader.tile_missing is False
