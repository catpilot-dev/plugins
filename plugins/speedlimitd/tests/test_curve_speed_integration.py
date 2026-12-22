"""speedlimitd's Curve Speed toggle against the real catpilot LongitudinalPlanner (openpilot 1.0).

Upstream's CurveSpeed puts a negative offset on the e2e ask in a curve; planner.accel_boost.update
is the next and last step on that ask. These tests drive the real planner with speedlimitd's real hook to prove
the neutralisation is wired end to end and fails safe. Skipped without the catpilot tree.
"""
import importlib.util
import os

import pytest

pytest.importorskip('openpilot.selfdrive.controls.lib.longitudinal_planner')
from opendbc.car.structs import car  # noqa: E402
from openpilot.cereal import log  # noqa: E402
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner  # noqa: E402
from openpilot.selfdrive.controls.tests.test_vtarget_plumbing import make_sm  # noqa: E402
from openpilot.selfdrive.plugins.hooks import HookRegistry  # noqa: E402
import openpilot.selfdrive.controls.lib.longitudinal_planner as planner_mod  # noqa: E402

_SLD_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_PLUGINS_DIR = os.path.dirname(_SLD_DIR)
A_E2E, V_EGO, V_CRUISE, N = 0.3, 20.0, 30.0, 33
T = [10.0 * (i / (N - 1)) ** 2 for i in range(N)]


@pytest.fixture
def env(tmp_path, monkeypatch):
  runtime = tmp_path / 'runtime'
  data = runtime / 'speedlimitd' / 'data'
  data.mkdir(parents=True)
  monkeypatch.setenv('PLUGINS_RUNTIME_DIR', str(runtime))
  monkeypatch.syspath_prepend(_PLUGINS_DIR)
  import config
  monkeypatch.setattr(config, 'PLUGINS_RUNTIME_DIR', str(runtime))
  spec = importlib.util.spec_from_file_location('sld_planner_hook_integration', os.path.join(_SLD_DIR, 'planner_hook.py'))
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  monkeypatch.setattr(mod, '_pid_alive', lambda name: True)
  mod._sl_data = {'curveCaps': True}
  mod._sl_data_t = mod.time.monotonic()
  reg = HookRegistry()
  reg._loaded = True
  monkeypatch.setattr(planner_mod, 'hooks', reg)
  return mod, reg, data


def e2e_ask(reg, curve=True):
  """The e2e ask as AccelBoost returns it (the planner's e2e candidate), i.e. after upstream's CurveSpeed offset."""
  CP = car.CarParams.new_message(openpilotLongitudinalControl=True, steerRatio=15.0, wheelbase=2.7,
                                 longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(CP, init_v=V_EGO, init_a=0.0)
  sm = make_sm(V_EGO, V_CRUISE)
  sm['selfdriveState'].personality = log.LongitudinalPersonality.relaxed   # no AccelBoost in the way
  m = sm['modelV2']
  m.action.desiredAcceleration = A_E2E
  m.position.t = T
  m.position.x = [V_EGO * t for t in T]
  m.velocity.x = [V_EGO] * N
  m.orientationRate.z = [0.2 if curve else 0.0] * N   # 20 m/s * 0.2 rad/s = 4 m/s^2 >= CurveSpeed's 2.8
  seen = []
  upstream_update = planner.accel_boost.update

  def observe(sm, e2e_in, curve_offset):
    seen.append(upstream_update(sm, e2e_in, curve_offset))
    return seen[-1]
  planner.accel_boost.update = observe
  planner.update(sm)
  assert len(seen) == 1
  return seen[0], planner


def register(mod, reg):
  reg.register('planner.curve_speed_enabled', 'speedlimitd', mod.on_curve_speed_enabled, 50)


def test_baseline_upstream_curve_speed_applies_without_speedlimitd(env):
  _, reg, _ = env
  ask, planner = e2e_ask(reg)
  assert ask < A_E2E and planner.curve_speed.accel_offset < 0.0


def test_toggle_on_neutralises_upstream_curve_speed(env):
  mod, reg, _ = env
  register(mod, reg)
  ask, planner = e2e_ask(reg)
  assert ask == pytest.approx(A_E2E)
  assert planner.curve_speed.accel_offset < 0.0   # upstream keeps tracking, only its offset is dropped


def test_toggle_off_leaves_upstream_curve_speed_active(env):
  mod, reg, data = env
  (data / 'CurveSpeedEnabled').write_text('0')
  register(mod, reg)
  ask, _ = e2e_ask(reg)
  upstream, _ = e2e_ask(_fresh_registry())
  assert ask < A_E2E and ask == pytest.approx(upstream)


def _fresh_registry():
  r = HookRegistry()
  r._loaded = True
  planner_mod.hooks = r   # restored by the env fixture's monkeypatch
  return r


@pytest.mark.parametrize('breakage', ['daemon_dead', 'no_state', 'stale_state', 'old_daemon', 'caps_off'])
def test_daemon_not_vouching_leaves_curve_speed_active(env, monkeypatch, breakage):
  mod, reg, _ = env
  if breakage == 'daemon_dead':
    monkeypatch.setattr(mod, '_pid_alive', lambda name: False)
  elif breakage == 'no_state':
    mod._sl_data = None
  elif breakage == 'stale_state':
    mod._sl_data_t -= 60.0
  elif breakage == 'old_daemon':
    mod._sl_data = {'confirmed': True}
  elif breakage == 'caps_off':
    mod._sl_data = {'curveCaps': False}
  register(mod, reg)
  ask, _ = e2e_ask(reg)
  assert ask < A_E2E


def test_raising_hook_leaves_curve_speed_active(env):
  _, reg, _ = env

  def boom(enabled, sm):
    raise RuntimeError('broken')
  reg.register('planner.curve_speed_enabled', 'speedlimitd', boom, 50)
  ask, _ = e2e_ask(reg)
  assert ask < A_E2E


def test_straight_road_unaffected(env):
  mod, reg, _ = env
  register(mod, reg)
  ask, _ = e2e_ask(reg, curve=False)
  assert ask == pytest.approx(A_E2E)
