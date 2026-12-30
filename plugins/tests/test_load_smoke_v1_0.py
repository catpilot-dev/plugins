"""Load smoke against the catpilot v1.0 tree: every plugin loads through the real registry and its
UI hooks run on raylib_nb's headless backend. Runs in a subprocess so nothing leaks into the suite.
Skipped when the interpreter cannot import the catpilot tree."""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
PLUGINS = REPO / 'plugins'
DRIVER = Path(__file__).with_name('_smoke_ui_driver.py')

try:
  import openpilot.selfdrive.plugins.registry  # noqa: F401
  import raylib_nb  # noqa: F401
except Exception:
  pytest.skip('catpilot v1.0 tree / raylib_nb not importable', allow_module_level=True)

EXPECTED = {'bmw-e9x-e8x', 'bus_logger', 'c3-compat', 'model_selector', 'screen_capture', 'speedlimitd', 'ui_mod'}


@pytest.fixture(scope='module')
def smoke(tmp_path_factory):
  scratch = tmp_path_factory.mktemp('smoke')
  env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
  p = subprocess.run([sys.executable, str(DRIVER), str(PLUGINS), str(scratch)], capture_output=True, text=True,
                     timeout=300, env=env, cwd=str(scratch))
  line = next((ln for ln in p.stdout.splitlines() if ln.startswith('RESULT ')), None)
  assert line, f'driver died (rc {p.returncode}):\n{p.stdout[-2000:]}\n{p.stderr[-2000:]}'
  return json.loads(line[len('RESULT '):])


def test_every_v1_plugin_is_discovered_and_loads(smoke):
  assert EXPECTED <= set(smoke['discovered'])
  assert smoke['errors'] == {}
  assert all(smoke['loaded'][pid] for pid in EXPECTED)


def test_ui_hooks_run_without_exceptions(smoke):
  assert smoke['problems'] == []
  for step in ('ui.settings_extend', 'ui.home_extend', 'ui.software_settings_extend',
               'render panel Driving', 'render panel Plugins', 'render home left', 'render home right',
               'overlays + screen capture hooks', 'ui.vehicle_settings'):
    assert step in smoke['ran'], step


def test_vehicle_rows_include_the_new_curve_speed_toggle(smoke):
  assert 'Curve Speed (speedlimitd)' in smoke['vehicle_rows']


def test_driving_panel_has_no_cruise_speed_memory_row(smoke):
  assert 'Personality' in smoke['driving_rows']
  assert 'Cruise Speed Memory' not in smoke['driving_rows']


def test_every_new_planner_hook_is_registered(smoke):
  h = smoke['hooks']
  assert h['planner.curve_speed_enabled'] == ['speedlimitd']
  assert 'ui.onroad_exp_button' not in h


def test_home_right_widget_fills_the_whole_column_it_is_given(smoke):
  """T2: the right widget owns the full column on 1.0 (no exp-button strip above it)."""
  assert smoke['right_column_ok'] is True
  assert smoke['right_texts'] > 0


def test_home_brand_emblem_appears_once_the_car_is_known_and_stays_inside_the_column(smoke):
  """openpilot 1.0 builds the home layout before ui_state.CP exists: the right widget must pick the brand up
  later, draw it inside its column, draw nothing for an unknown brand, and stay a plain logo."""
  e = smoke['emblem']
  col_x, col_y, col_w, col_h = e['col']
  assert e['unknown_car_yet'] == [] and e['no_texture_yet'] is True
  assert e['bmw_tex_id'] != 0 and e['bmw_size'] == [260, 260]
  assert len(e['bmw']) == 1
  tid, x, y, w, h = e['bmw'][0]
  assert tid == e['bmw_tex_id']
  assert col_x <= x and x + w <= col_x + col_w and col_y <= y and y + h <= col_y + col_h
  assert e['other_texture'] is True and e['other'] == [] and e['other_fingerprint'] == 'NOT A CAR'


def test_onroad_emblem_ring_follows_a_real_selfdrive_state(smoke):
  """Real capnp personality enum, real ui_state, real raylib: each colour while openpilot controls the speed, else none."""
  rings = smoke['rings']
  assert rings['emblem_loaded'] is True
  for no_ring in ('not_received', 'lka_mode', 'disengaged'):
    assert rings[no_ring] == {'drawn': [], 'pixel': [0, 0, 0]}, no_ring
  # stock alert orange, engaged green and disengaged blue; the orange is slightly transparent (alpha 0xF1)
  for personality, color, alpha in (('aggressive', [0xDA, 0x6F, 0x25], 0xF1), ('standard', [0x16, 0x7F, 0x40], 0xFF),
                                    ('relaxed', [0x12, 0x28, 0x39], 0xFF)):
    assert rings[personality]['drawn'] == [color], personality
    assert rings[personality]['pixel'] == pytest.approx([c * alpha / 255 for c in color], abs=2), personality


def test_emblem_widget_is_non_interactive_and_writes_no_params():
  src = (REPO / 'plugins' / 'ui_mod' / 'drive_stats.py').read_text()
  for forbidden in ('.put(', 'put_bool', 'put_nonblocking', 'ExperimentalMode', '_handle_mouse_release', 'set_click_callback'):
    assert forbidden not in src, forbidden
  assert 'texture.id != 0' in src and 'rl.load_image(emblem_path)' in src
