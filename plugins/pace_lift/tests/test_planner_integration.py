"""Pace Lift against the real catpilot LongitudinalPlanner (openpilot 1.0).

Proves the bypass is wired end to end, not just that the hook returns False:
the planner hands the e2e candidate to planner.e2e_accel after upstream's
AccelBoost, so the value seen there shows whether AccelBoost was applied.
Skipped when the catpilot tree (with its venv) is not importable.
"""
import importlib.util
import os
import sys

import pytest

pytest.importorskip('openpilot.selfdrive.controls.lib.longitudinal_planner')
from opendbc.car.structs import car  # noqa: E402
from openpilot.cereal import log  # noqa: E402
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner  # noqa: E402
from openpilot.selfdrive.controls.tests.test_vtarget_plumbing import make_sm  # noqa: E402
from openpilot.selfdrive.plugins.hooks import HookRegistry  # noqa: E402
import openpilot.selfdrive.controls.lib.longitudinal_planner as planner_mod  # noqa: E402

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_PLUGINS_DIR = os.path.dirname(_PLUGIN_DIR)
A_E2E, V_EGO, V_CRUISE, N = 0.3, 20.0, 30.0, 33
T = [10.0 * (i / (N - 1)) ** 2 for i in range(N)]
Personality = log.LongitudinalPersonality


@pytest.fixture
def env(tmp_path, monkeypatch):
  runtime = tmp_path / 'runtime'
  data = runtime / 'pace_lift' / 'data'
  data.mkdir(parents=True)
  monkeypatch.setenv('PLUGINS_RUNTIME_DIR', str(runtime))
  monkeypatch.syspath_prepend(_PLUGINS_DIR)
  import config
  monkeypatch.setattr(config, 'PLUGINS_RUNTIME_DIR', str(runtime))
  spec = importlib.util.spec_from_file_location('pace_lift_hook_planner_test', os.path.join(_PLUGIN_DIR, 'hook.py'))
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  mod._pub_ok = False
  reg = HookRegistry()
  reg._loaded = True  # no plugin discovery
  monkeypatch.setattr(planner_mod, 'hooks', reg)
  return mod, reg, data


def load_pace_lift(mod, reg):
  reg.register('planner.accel_boost_enabled', 'pace_lift', mod.on_accel_boost_enabled, 50)
  reg.register('planner.e2e_accel', 'pace_lift', mod.on_e2e_accel, 50)


def e2e_after_boost(reg, personality=Personality.aggressive):
  """The e2e ask as it arrives at planner.e2e_accel, i.e. after upstream's AccelBoost."""
  CP = car.CarParams.new_message(openpilotLongitudinalControl=True, steerRatio=15.0, wheelbase=2.7,
                                 longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(CP, init_v=V_EGO, init_a=0.0)
  sm = make_sm(V_EGO, V_CRUISE)
  sm['selfdriveState'].personality = personality
  sm['carControl'].longActive = True
  m = sm['modelV2']
  m.action.desiredAcceleration = A_E2E
  m.position.t = T
  m.position.x = [(V_EGO + 2.0) * t for t in T]   # clear road, plan 2 m/s ahead: full AccelBoost gate
  m.velocity.x = [V_EGO] * N
  seen = []
  reg.register('planner.e2e_accel', 'observer', lambda a, *args: seen.append(a) or a, 10)  # runs first
  planner.update(sm)
  assert len(seen) == 1
  return seen[0]


def test_baseline_upstream_boost_applies_without_pace_lift(env):
  _, reg, _ = env
  assert e2e_after_boost(reg) > A_E2E + 0.05


def test_pace_lift_on_bypasses_accel_boost(env):
  mod, reg, data = env
  (data / 'PaceLiftEnabled').write_text('1')
  load_pace_lift(mod, reg)
  assert e2e_after_boost(reg) == pytest.approx(A_E2E)


@pytest.mark.parametrize('toggle', ['0', None])
def test_pace_lift_off_leaves_accel_boost_on(env, toggle):
  mod, reg, data = env
  if toggle is not None:
    (data / 'PaceLiftEnabled').write_text(toggle)
  base = e2e_after_boost(env[1])
  reg2 = HookRegistry()
  reg2._loaded = True
  planner_mod.hooks = reg2   # monkeypatch fixture restores it
  load_pace_lift(mod, reg2)
  assert e2e_after_boost(reg2) == pytest.approx(base)


def test_pace_lift_not_loaded_leaves_accel_boost_on(env):
  _, reg, _ = env
  assert e2e_after_boost(reg) > A_E2E + 0.05


def test_raising_hook_leaves_accel_boost_on(env):
  mod, reg, data = env
  (data / 'PaceLiftEnabled').write_text('1')

  def boom(enabled, sm):
    raise RuntimeError('broken')
  reg.register('planner.accel_boost_enabled', 'pace_lift', boom, 50)
  assert e2e_after_boost(reg) > A_E2E + 0.05


def test_lift_hook_failing_brings_accel_boost_back(env, monkeypatch):
  """Real registry: if the lift raises, the next cycle's AccelBoost is on again."""
  mod, reg, data = env
  (data / 'PaceLiftEnabled').write_text('1')
  load_pace_lift(mod, reg)
  assert e2e_after_boost(reg) == pytest.approx(A_E2E)
  monkeypatch.setattr(mod, '_on_e2e_accel', lambda *a, **k: (_ for _ in ()).throw(RuntimeError('lift broke')))
  e2e_after_boost(reg)            # the failing cycle (registry returns the default on the raise)
  mod.on_e2e_accel(0.1, 20.0, 30.0, 1.0, {})   # direct: the plugin's own guard marks the failure
  assert e2e_after_boost(reg) > A_E2E + 0.05


def test_lift_is_active_on_the_real_planner(env):
  """No experimentalMode anywhere: the lift moves the e2e ask once the rise rate has run."""
  mod, reg, data = env
  (data / 'PaceLiftEnabled').write_text('1')
  load_pace_lift(mod, reg)
  clock = [1000.0]
  mod._clock = lambda: clock[0]
  CP = car.CarParams.new_message(openpilotLongitudinalControl=True, steerRatio=15.0, wheelbase=2.7,
                                 longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(CP, init_v=V_EGO, init_a=0.0)
  sm = make_sm(V_EGO, V_CRUISE)
  sm['selfdriveState'].personality = Personality.aggressive
  sm['carControl'].longActive = True
  sm['carState'].gasPressed = False
  sm['carState'].brakePressed = False
  m = sm['modelV2']
  m.action.desiredAcceleration = A_E2E
  m.position.t = T
  m.position.x = [(V_EGO + 2.0) * t for t in T]
  m.velocity.t = T
  m.velocity.x = [V_EGO + 2.0] * N
  m.orientationRate.z = [0.0] * N
  seen = []
  reg.register('planner.e2e_accel', 'observer', lambda a, *args: seen.append(a) or a, 90)  # runs after pace_lift
  for _ in range(30):
    clock[0] += 0.05
    planner.update(sm)
  assert mod._lift > 0.1
  assert seen[-1] > A_E2E + 0.1
