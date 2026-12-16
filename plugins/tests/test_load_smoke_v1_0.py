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

# c3_compat is retargeted to 1.0 separately; it is excluded by its own manifest bounds until then.
EXPECTED = {'bmw-e9x-e8x', 'bus_logger', 'lane_keeping', 'model_selector', 'pace_lift', 'screen_capture',
            'speedlimitd', 'ui_mod'}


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
  assert 'Arc Smooth' in smoke['vehicle_rows']


def test_every_new_planner_hook_is_registered(smoke):
  h = smoke['hooks']
  assert h['planner.accel_boost_enabled'] == ['pace_lift']
  assert h['planner.curve_speed_enabled'] == ['speedlimitd']
  assert 'ui.onroad_exp_button' not in h


def test_home_right_widget_fills_the_whole_column_it_is_given(smoke):
  """T2: the right widget owns the full column on 1.0 (no exp-button strip above it)."""
  assert smoke['right_column_ok'] is True
  assert smoke['right_texts'] > 0
