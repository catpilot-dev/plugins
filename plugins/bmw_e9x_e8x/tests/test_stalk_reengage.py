"""Speed-stalk press that re-engages DCC while openpilot is already engaged (LKA).

User rule: MAX speed (carState.vCruise) is only changed while engaged, never by
a re-engage. In LKA mode openpilot is enabled with DCC off, so the stalk press
that brings DCC back up used to step v_cruise through stock VCruiseHelper (29 of
31 resumes over 14 drives, e.g. 126 -> 127). Such a press now emits no
accelCruise/decelCruise ButtonEvents at all.
"""
import importlib
import os
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

from test_helpers import (make_carstate_mocks, make_cereal_mocks, make_stalk_carstate,
                          make_stalk_carcontrol, FakeVL)


@pytest.fixture(autouse=True)
def _mocks(monkeypatch):
  for name, mod in make_carstate_mocks().items():
    monkeypatch.setitem(sys.modules, name, mod)
  for name, mod in make_cereal_mocks().items():
    monkeypatch.setitem(sys.modules, name, mod)


def _parser():
  return SimpleNamespace(vl=FakeVL())


class _Rig:
  """A real BMW CarState stepped one frame at a time from fake DCC/stalk signals."""

  def __init__(self, monkeypatch):
    import bmw.carstate as mod
    importlib.reload(mod)
    monkeypatch.setattr(mod, 'DBC', {'E90': {'pt': 'x'}})
    monkeypatch.setattr(mod, 'toggle_speed_limit_confirm', lambda: None)
    from bmw.values import BmwFlags
    CP = MagicMock()
    CP.carFingerprint = 'E90'
    CP.flags = BmwFlags.DYNAMIC_CRUISE_CONTROL
    CP.minEnableSpeed = 30 / 3.6
    self.mod = mod
    self.cs = mod.CarState(CP)
    self.cs.is_metric = True   # skip the one-shot unit probe

  def step(self, *, op_enabled, dcc, stalk=0):
    """One frame. stalk: +1 / -1 for the speed stalk, 0 released. Returns buttonEvents."""
    self.cs.op_enabled = op_enabled
    pt, f, aux = _parser(), _parser(), _parser()
    pt.vl['DynamicCruiseControlStatus']['CruiseActive'] = 1 if dcc else 0
    f.vl['CruiseControlStalk']['plus1'] = 1 if stalk > 0 else 0
    f.vl['CruiseControlStalk']['minus1'] = 1 if stalk < 0 else 0
    ret = self.cs.update({0: pt, 2: f, 3: aux})
    return [(b.type, b.pressed) for b in ret.buttonEvents]


@pytest.fixture
def rig(monkeypatch):
  return _Rig(monkeypatch)


def _speed(events, kind):
  return [e for e in events if e[0] == kind]


def _run(rig, frames):
  """frames: [(op_enabled, dcc, stalk)] -> list of per-frame event lists."""
  return [rig.step(op_enabled=o, dcc=d, stalk=s) for o, d, s in frames]


class TestStalkReengageInLka:
  def test_stalk_reengage_in_lka_emits_no_speed_events(self, rig):
    # LKA (op on, DCC off): press up, DCC engages mid-press, release.
    out = _run(rig, [(True, False, 0), (True, False, 1), (True, False, 1),
                     (True, True, 1), (True, True, 1), (True, True, 0), (True, True, 0)])
    assert all(_speed(e, 'accelCruise') == [] for e in out)
    assert all(_speed(e, 'decelCruise') == [] for e in out)

  def test_stalk_reengage_decel_emits_no_speed_events(self, rig):
    out = _run(rig, [(True, False, 0), (True, False, -1), (True, False, -1),
                     (True, True, -1), (True, True, 0), (True, True, 0)])
    assert all(_speed(e, 'accelCruise') == [] for e in out)
    assert all(_speed(e, 'decelCruise') == [] for e in out)

  def test_stalk_adjust_while_dcc_engaged_emits_events(self, rig):
    out = _run(rig, [(True, True, 0), (True, True, 1), (True, True, 1), (True, True, 0)])
    assert out[1] == [('accelCruise', True)]
    assert out[3] == [('accelCruise', False)]

  def test_stalk_press_while_disengaged_emits_events(self, rig):
    # op off, DCC off: the LKA engage gesture (should_button_enable source 2) keeps its release edge.
    out = _run(rig, [(False, False, 0), (False, False, 1), (False, False, 1), (False, False, 0)])
    assert out[1] == [('accelCruise', True)]
    assert out[3] == [('accelCruise', False)]
    out = _run(rig, [(False, False, -1), (False, False, 0)])
    assert out[0] == [('decelCruise', True)]
    assert out[1] == [('decelCruise', False)]

  def test_reengage_latch_clears_after_release(self, rig):
    _run(rig, [(True, False, 0), (True, False, 1), (True, True, 1), (True, True, 0)])
    out = _run(rig, [(True, True, 0), (True, True, 1), (True, True, 1), (True, True, 0)])
    assert out[1] == [('accelCruise', True)]
    assert out[3] == [('accelCruise', False)]

  def test_other_buttons_unaffected_during_reengage(self, rig):
    # cancel is not a speed event: it must still come through during the suppressed press
    rig.step(op_enabled=True, dcc=False, stalk=0)
    rig.step(op_enabled=True, dcc=False, stalk=1)
    rig.cs.prev_cruise_stalk_cancel = False
    pt, f, aux = _parser(), _parser(), _parser()
    f.vl['CruiseControlStalk']['plus1'] = 1
    f.vl['CruiseControlStalk']['cancel'] = 1
    rig.cs.op_enabled = True
    ret = rig.cs.update({0: pt, 2: f, 3: aux})
    assert [(b.type, b.pressed) for b in ret.buttonEvents] == [('cancel', True)]


class TestCarControllerSetsOpEnabled:
  @pytest.mark.parametrize('enabled', [True, False])
  def test_carcontroller_sets_op_enabled(self, monkeypatch, enabled):
    import bmw.carcontroller as mod
    importlib.reload(mod)
    from bmw.values import BmwFlags
    CP = MagicMock()
    CP.flags = BmwFlags.STEPPER_SERVO_CAN | BmwFlags.DYNAMIC_CRUISE_CONTROL
    CP.minEnableSpeed = 30 / 3.6
    monkeypatch.setattr(mod.bmwcan, 'create_steer_command', lambda *a, **k: ('steer',))
    cc = mod.CarController({0: 'bmw_e9x_e8x'}, CP)
    cs = make_stalk_carstate(szl_counter=0)
    cs.out.steeringRateDeg = 0.0
    cs.out.steeringPressed = False
    ctrl = make_stalk_carcontrol(accel=0.0, v_target=24.0, enabled=enabled)
    cs.op_enabled = not enabled
    cc.update(ctrl, cs, 10_000_000)
    assert cs.op_enabled is enabled

  def test_carstate_op_enabled_defaults_false(self, rig):
    from bmw.carstate import CarState
    assert CarState(rig.cs.CP).op_enabled is False
