"""Tests for osm_query — tile reading, way matching, highwayType support."""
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
