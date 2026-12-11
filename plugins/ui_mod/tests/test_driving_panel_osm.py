"""Driving panel — the OSM Data Integration toggle, with mapd gone.

Source inspection: the panel needs raylib and a UI state, so it is checked by
what it reads and writes rather than rendered.
"""
import os

DRIVING_PANEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'driving_panel.py')


def _src():
  with open(DRIVING_PANEL) as f:
    return f.read()


def test_no_map_curve_lookahead_param():
  src = _src()
  assert 'MapdCurveLookahead' not in src
  assert 'Map Curve Look-ahead' not in src


def test_osm_toggle_title_and_param():
  src = _src()
  assert '"OSM Data Integration"' in src
  assert 'Mapd/OSM' not in src
  assert "read_plugin_param('speedlimitd', 'OsmDataIntegration')" in src
  assert "write_plugin_param('speedlimitd', 'OsmDataIntegration'" in src


def _load_osm_tiles_missing(media_dir, plugin_param=''):
  """Extract _osm_tiles_missing from the panel source and bind stub globals
  (the module itself needs raylib)."""
  import ast
  tree = ast.parse(_src())
  fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == '_osm_tiles_missing')
  ns = {'os': os, 'MEDIA_DIR': str(media_dir),
        'read_plugin_param': lambda plugin, key, default='': plugin_param}
  exec(compile(ast.Module([fn], []), DRIVING_PANEL, 'exec'), ns)
  return ns['_osm_tiles_missing']


def _touch(path):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path, 'wb') as f:
    f.write(b'x')


def test_tiles_missing_counts_only_offline_hw(tmp_path):
  fn = _load_osm_tiles_missing(tmp_path)
  assert fn() is True
  # a legacy pfeifer tile does not count
  _touch(os.path.join(str(tmp_path), '0/osm/offline/30/120/tile'))
  assert fn() is True
  _touch(os.path.join(str(tmp_path), '0/osm/offline_hw/30/120/tile'))
  assert fn() is False


def test_tiles_missing_persisted_param_wins(tmp_path):
  _touch(os.path.join(str(tmp_path), '0/osm/offline_hw/30/120/tile'))
  assert _load_osm_tiles_missing(tmp_path, '1')() is True
  assert _load_osm_tiles_missing(tmp_path, '0')() is False


def test_panel_source_does_not_reference_pfeifer_dir():
  assert '0/osm/offline\'' not in _src()
