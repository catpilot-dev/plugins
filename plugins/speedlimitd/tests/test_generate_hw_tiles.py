"""Tests for the offline_hw tile generator — binning, filtering, capnp output.

generate_hw_tiles.py only imports argparse/math/os/re/sys at module level —
capnp is imported lazily inside write_tiles() — so the pure-function tests
(highway filter, binning, maxspeed/maxspeed:lanes parsing) run with no capnp
present. Only TestWriteTiles actually builds/reads a capnp tile, so the
capnp gate is scoped to that class alone via an autouse fixture, instead of
skipping the whole module.
"""
import os
import sys

import pytest

PKG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
TOOLS_DIR = os.path.join(PKG_DIR, 'tools')
for p in (TOOLS_DIR, PKG_DIR, os.path.abspath(os.path.join(PKG_DIR, '..'))):
  if p not in sys.path:
    sys.path.insert(0, p)


@pytest.fixture
def gen():
  import generate_hw_tiles as mod
  return mod


def _way(name='', highway='tertiary', nodes=None, **kw):
  return {'name': name, 'ref': kw.get('ref', ''), 'highway': highway,
          'maxspeed': kw.get('maxspeed', 0.0), 'lanes': kw.get('lanes', 0),
          'oneway': kw.get('oneway', False),
          'nodes': nodes or [(31.31, 121.53), (31.32, 121.54)]}


class TestHighwayFilter:
  def test_drivable_types_kept(self, gen):
    for hw in ('motorway', 'trunk', 'primary', 'secondary', 'tertiary',
               'residential', 'unclassified', 'living_street', 'service',
               'motorway_link', 'trunk_link', 'primary_link'):
      assert gen.is_drivable_highway(hw), hw

  def test_non_drivable_types_dropped(self, gen):
    for hw in ('footway', 'cycleway', 'path', 'steps', 'pedestrian',
               'track', 'construction', 'proposed', 'corridor', ''):
      assert not gen.is_drivable_highway(hw), hw


class TestBinning:
  def test_way_lands_in_its_tile(self, gen):
    ways = [_way(name='白城路', nodes=[(31.3136, 121.5394), (31.3202, 121.5394)])]
    tiles = gen.bin_ways_into_tiles(ways)
    assert (31.25, 121.5) in tiles
    assert tiles[(31.25, 121.5)][0]['name'] == '白城路'

  def test_spanning_way_lands_in_all_touched_tiles(self, gen):
    # Way crossing the 31.25 lat boundary appears in both tiles
    ways = [_way(nodes=[(31.24, 121.53), (31.26, 121.53)])]
    tiles = gen.bin_ways_into_tiles(ways)
    assert (31.0, 121.5) in tiles
    assert (31.25, 121.5) in tiles

  def test_bbox_filter_excludes_outside_ways(self, gen):
    ways = [_way(nodes=[(31.31, 121.53), (31.32, 121.54)]),
            _way(name='far', nodes=[(39.9, 116.4), (39.91, 116.41)])]
    tiles = gen.bin_ways_into_tiles(ways, bbox=(31.0, 121.0, 32.0, 122.0))
    all_names = [w['name'] for tws in tiles.values() for w in tws]
    assert 'far' not in all_names


class TestWriteTiles:
  @pytest.fixture(autouse=True)
  def _require_capnp(self):
    pytest.importorskip('capnp')

  def test_written_tile_readable_by_osm_query(self, gen, tmp_path, monkeypatch):
    # Full round trip: generate → write → query via OsmTileReader
    monkeypatch.setenv('MEDIA_DIR', str(tmp_path))
    for mod in ('config', 'osm_query'):
      sys.modules.pop(mod, None)
    import importlib
    import osm_query
    importlib.reload(osm_query)

    ways = [_way(name='白城路', highway='tertiary',
                 nodes=[(31.3136, 121.5394), (31.3202, 121.5394)])]
    tiles = gen.bin_ways_into_tiles(ways)
    out_dir = os.path.join(str(tmp_path), '0/osm/offline_hw')
    gen.write_tiles(tiles, out_dir)

    reader = osm_query.OsmTileReader()
    import time
    result = None
    for _ in range(100):
      result = reader.query(31.3137, 121.5395)
      if result is not None:
        break
      time.sleep(0.02)
    assert result is not None
    assert result['roadName'] == '白城路'
    assert result['highwayType'] == 'tertiary'

  def test_negative_and_oversize_lanes_clamped(self, gen, tmp_path):
    # OSM has junk like lanes=-1; UInt8 write must not blow up.
    ways = [_way(lanes=-1, nodes=[(31.31, 121.53), (31.32, 121.54)]),
            _way(lanes=999, nodes=[(31.31, 121.53), (31.32, 121.54)])]
    tiles = gen.bin_ways_into_tiles(ways)
    assert gen.write_tiles(tiles, str(tmp_path / 'offline_hw')) == 1

  def test_tile_file_layout_matches_reader(self, gen, tmp_path):
    ways = [_way(nodes=[(31.3136, 121.5394), (31.3202, 121.5394)])]
    tiles = gen.bin_ways_into_tiles(ways)
    out_dir = str(tmp_path / 'offline_hw')
    gen.write_tiles(tiles, out_dir)
    expected = os.path.join(
      out_dir, '30', '120',
      '31.250000_121.500000_31.500000_121.750000')
    assert os.path.isfile(expected)


class TestMaxspeedParse:
  def test_plain_kph(self, gen):
    assert gen.parse_maxspeed('40') == pytest.approx(40 / 3.6)

  def test_kmh_suffix(self, gen):
    assert gen.parse_maxspeed('60 km/h') == pytest.approx(60 / 3.6)

  def test_unparseable(self, gen):
    assert gen.parse_maxspeed('walk') == 0.0
    assert gen.parse_maxspeed('') == 0.0
    assert gen.parse_maxspeed(None) == 0.0


class TestMaxspeedLanesParse:
  def test_multi_lane_collapses_to_maximum(self, gen):
    # 100|80|80|80 -> the mainline (fastest posted) lane, 100: speedlimitd's
    # OSM path already targets the mainline limit elsewhere (the G/S
    # expressway table returns 100-120 for a motorway), so collapsing to
    # the slowest lane would make this path read MORE conservative than
    # the vision fallback it replaces.
    assert gen.parse_maxspeed_lanes('100|80|80|80') == pytest.approx(100 / 3.6)

  def test_unspecified_middle_lane_skipped(self, gen):
    assert gen.parse_maxspeed_lanes('100||80') == pytest.approx(100 / 3.6)

  def test_single_lane(self, gen):
    assert gen.parse_maxspeed_lanes('80') == pytest.approx(80 / 3.6)

  def test_unparseable(self, gen):
    assert gen.parse_maxspeed_lanes('') == 0.0
    assert gen.parse_maxspeed_lanes(None) == 0.0
    assert gen.parse_maxspeed_lanes('|') == 0.0

  def test_mph_lane_value_converts(self, gen):
    assert gen.parse_maxspeed_lanes('65 mph|55 mph') == pytest.approx(65 * 1.609344 / 3.6)


class TestResolveWayMaxspeed:
  def test_scalar_only(self, gen):
    assert gen.resolve_way_maxspeed({'maxspeed': '100'}) == pytest.approx(100 / 3.6)

  def test_lanes_fallback_when_scalar_absent(self, gen):
    assert gen.resolve_way_maxspeed({'maxspeed:lanes': '100|80|80|80'}) == pytest.approx(100 / 3.6)

  def test_scalar_wins_over_lanes(self, gen):
    tags = {'maxspeed': '100', 'maxspeed:lanes': '60|60|60|60'}
    assert gen.resolve_way_maxspeed(tags) == pytest.approx(100 / 3.6)

  def test_lanes_forward_used_when_lanes_absent(self, gen):
    assert gen.resolve_way_maxspeed(
        {'maxspeed:lanes:forward': '100|80|80|80'}) == pytest.approx(100 / 3.6)

  def test_nothing_tagged_returns_zero(self, gen):
    assert gen.resolve_way_maxspeed({}) == 0.0


# ---------------------------------------------------------------------------
# Spill (per-2°-cell) generation path vs the original in-memory path
# ---------------------------------------------------------------------------

def _make_pbf(path):
  """Tiny synthetic extract exercising cell borders, ordering and junk tags."""
  osmium = pytest.importorskip('osmium')
  from osmium.osm import mutable as mu
  w = osmium.SimpleWriter(path)
  nid = [0]
  wid = [0]

  def way(pts, **tags):
    ids = []
    for lat, lon in pts:
      nid[0] += 1
      w.add_node(mu.Node(id=nid[0], location=(lon, lat), tags={}))
      ids.append(nid[0])
    return ids, tags

  specs = []
  # in-tile way, plus two more ways in the same tile: in-tile order must be pbf order
  specs.append(way([(31.3136, 121.5394), (31.3202, 121.5394)], highway='tertiary', name='白城路', maxspeed='60'))
  specs.append(way([(31.31, 121.50), (31.32, 121.60)], highway='primary', ref='G15', **{'maxspeed:lanes': '100|80'}))
  specs.append(way([(31.40, 121.52), (31.30, 121.53), (31.35, 121.74)], highway='service', lanes='abc', oneway='yes'))
  # corner of four 2-degree cells (lat 30 / lon 120): spans all of them
  specs.append(way([(29.9, 119.9), (30.1, 120.1)], highway='motorway', ref='S20', maxspeed='120 km/h', lanes='4'))
  # max_lat exactly on a cell border
  specs.append(way([(29.5, 121.1), (30.0, 121.1)], highway='trunk', name='border', lanes='-1'))
  # min_lat exactly on a cell border, lon exactly on a border
  specs.append(way([(30.0, 122.0), (30.2, 122.3)], highway='secondary', lanes='999'))
  # long way crossing three cells east-west
  specs.append(way([(31.1, 119.5), (31.1, 121.0), (31.1, 123.4)], highway='residential', name='long'))
  # mph
  specs.append(way([(33.0, 117.0), (33.01, 117.01)], highway='unclassified', maxspeed='30 mph', oneway='1'))
  # not drivable: dropped
  specs.append(way([(31.31, 121.53), (31.32, 121.54)], highway='footway'))
  # far away: dropped by bbox in the bbox variant
  specs.append(way([(39.9, 116.4), (39.91, 116.41)], highway='primary', name='far'))
  # a way with a single node: dropped
  specs.append(way([(31.5, 121.5)], highway='primary'))
  # same coordinates as an earlier way, later in the file
  specs.append(way([(31.3136, 121.5394), (31.3202, 121.5394)], highway='tertiary', name='dup'))
  for ids, tags in specs:
    wid[0] += 1
    w.add_way(mu.Way(id=wid[0], nodes=ids, tags=tags))
  w.close()


def _tree(root):
  out = {}
  for dp, _, fns in os.walk(root):
    for fn in fns:
      p = os.path.join(dp, fn)
      with open(p, 'rb') as f:
        out[os.path.relpath(p, root)] = f.read()
  return out


class TestSpillGeneration:
  @pytest.fixture(autouse=True)
  def _require(self):
    pytest.importorskip('capnp')
    pytest.importorskip('osmium')

  @pytest.mark.parametrize('bbox', [None, (30.5, 120.8, 32.0, 122.2)])
  def test_spill_output_identical_to_inmemory(self, gen, tmp_path, bbox):
    pbf = str(tmp_path / 'x.osm.pbf')
    _make_pbf(pbf)
    a, b = str(tmp_path / 'mem'), str(tmp_path / 'spill')
    n_a = gen.generate_tiles_inmemory(pbf, a, bbox=bbox)
    n_b = gen.generate_tiles_spilled(pbf, b, work_dir=str(tmp_path / 'work'), bbox=bbox)
    assert n_a == n_b > 0
    ta, tb = _tree(a), _tree(b)
    assert sorted(ta) == sorted(tb)
    assert all(ta[k] == tb[k] for k in ta)

  def test_identity_covers_multiple_cells(self, gen, tmp_path):
    # guards the test fixture itself: the corner way must land in several cells
    pbf = str(tmp_path / 'x.osm.pbf')
    _make_pbf(pbf)
    out = str(tmp_path / 'o')
    gen.generate_tiles_inmemory(pbf, out)
    cells = {tuple(k.split(os.sep)[:2]) for k in _tree(out)}
    assert len(cells) >= 6

  def test_cell_binning_partitions_the_full_binning(self, gen):
    ways = [
      _way(name='a', nodes=[(29.9, 119.9), (30.1, 120.1)]),
      _way(name='b', nodes=[(31.1, 119.5), (31.1, 121.0), (31.1, 123.4)]),
      _way(name='c', nodes=[(29.5, 121.1), (30.0, 121.1)]),
      _way(name='d', nodes=[(31.31, 121.53), (31.32, 121.54)]),
      _way(name='e', nodes=[(31.30, 121.50), (31.33, 121.55)]),
    ]
    full = gen.bin_ways_into_tiles(ways)
    parts = {}
    for cell in sorted({c for w in ways for c in gen.cells_of_way(w)}):
      sub = gen.bin_ways_into_tiles([w for w in ways if cell in gen.cells_of_way(w)], cell=cell)
      for key, tws in sub.items():
        assert key not in parts, 'tile produced by two cells'
        assert (gen._cell_of(*key)) == cell
        parts[key] = tws
    assert sorted(parts) == sorted(full)
    for key in full:
      assert [w['name'] for w in parts[key]] == [w['name'] for w in full[key]]

  def test_cells_of_way_border_cases(self, gen):
    # max_lat exactly 30.0 still reaches the 30..32 cell (a tile starts at 30.0)
    assert (30, 120) in gen.cells_of_way(_way(nodes=[(29.5, 121.1), (30.0, 121.1)]))
    assert gen.cells_of_way(_way(nodes=[(31.31, 121.53), (31.32, 121.54)])) == [(30, 120)]

  def test_pack_roundtrip(self, gen):
    ways = [
      {'name': '白城路', 'ref': 'S20', 'highway': 'motorway', 'maxspeed': 33.3333333333,
       'lanes': 4, 'oneway': True, 'nodes': [(31.1234567, 121.7654321), (31.2, 121.8)]},
      {'name': '', 'ref': '', 'highway': 'service', 'maxspeed': 0.0,
       'lanes': 0, 'oneway': False, 'nodes': [(0.0, 0.0), (-1.5, 2.5), (3.0, 4.0)]},
    ]
    buf = b''.join(gen.pack_way(w) for w in ways)
    assert gen.unpack_ways(buf) == ways

  def test_work_dir_spill_removed(self, gen, tmp_path):
    pbf = str(tmp_path / 'x.osm.pbf')
    _make_pbf(pbf)
    work = tmp_path / 'work'
    gen.generate_tiles_spilled(pbf, str(tmp_path / 'o'), work_dir=str(work))
    assert work.exists() and list(work.iterdir()) == []

  def test_default_work_dir_is_temp_and_removed(self, gen, tmp_path, monkeypatch):
    import tempfile
    tmp_root = tmp_path / 'tmproot'
    tmp_root.mkdir()
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_root))
    pbf = str(tmp_path / 'x.osm.pbf')
    _make_pbf(pbf)
    gen.generate_tiles_spilled(pbf, str(tmp_path / 'o'))
    assert list(tmp_root.iterdir()) == []

  def test_cli_work_dir_flag(self, gen, tmp_path, monkeypatch):
    pbf = str(tmp_path / 'x.osm.pbf')
    _make_pbf(pbf)
    out = str(tmp_path / 'cli_out')
    monkeypatch.setattr(sys, 'argv', ['generate_hw_tiles.py', '--pbf', pbf, '--out', out,
                                      '--work-dir', str(tmp_path / 'w')])
    gen.main()
    ref = str(tmp_path / 'ref')
    gen.generate_tiles_inmemory(pbf, ref)
    assert _tree(out) == _tree(ref)

  def test_identical_with_tiny_flush_buffer(self, gen, tmp_path, monkeypatch):
    # forces a spill-file append after every way: order must survive many flushes
    monkeypatch.setattr(gen, 'SPILL_FLUSH_BYTES', 1)
    pbf = str(tmp_path / 'x.osm.pbf')
    _make_pbf(pbf)
    a, b = str(tmp_path / 'mem'), str(tmp_path / 'spill')
    gen.generate_tiles_inmemory(pbf, a)
    gen.generate_tiles_spilled(pbf, b, work_dir=str(tmp_path / 'w'))
    assert _tree(a) == _tree(b)
