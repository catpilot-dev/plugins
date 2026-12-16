"""Tests for LKA mode — two-stage disengagement event filter.

FULL (lat+long, DCC on) → LKA (lat only) on cancel/brake/DCC drop;
LKA → OFF on a cancel press whose rising edge occurs while already in LKA.
Brief: .superpowers/sdd/2026-08-14-bmw-lka-mode/lka-mode-brief.md
"""
import os
import sys
from enum import IntEnum
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

from test_helpers import install_all_mocks


class EventName(IntEnum):
  """Subset of log.OnroadEvent.EventName used by lka_mode. Values are arbitrary
  (the filter only passes identities through); real cereal values differ."""
  pedalPressed = 1
  buttonCancel = 2
  doorOpen = 3
  steerSaturated = 4
  wrongGear = 5
  pcmDisable = 6
  gasPressedOverride = 7
  resumeBlocked = 8
  startupCruiseCanceled = 9


class ButtonType(IntEnum):
  """Subset of car.CarState.ButtonEvent.Type."""
  cancel = 0
  resumeCruise = 1
  accelCruise = 2
  decelCruise = 3


class GearShifter(IntEnum):
  """Subset of car.CarState.GearShifter."""
  unknown = 0
  park = 1
  drive = 2
  neutral = 3
  reverse = 4


@pytest.fixture(autouse=True)
def mock_deps(monkeypatch):
  install_all_mocks(monkeypatch)
  # lka_mode does `from openpilot.cereal import log` and `from
  # opendbc.car.structs import car` — wire the enums it reads onto the
  # installed mocks so tests and filter share identities.
  cereal_mock = sys.modules['openpilot.cereal']
  cereal_mock.log.OnroadEvent.EventName = EventName
  car_mock = MagicMock()
  car_mock.CarState.ButtonEvent.Type = ButtonType
  car_mock.CarState.GearShifter = GearShifter
  sys.modules['opendbc.car.structs'].car = car_mock


class FakeEvents:
  """Mirror of the openpilot Events API the filter uses (events list + add)."""
  def __init__(self, names):
    self.events = list(names)

  def add(self, name):
    self.events.append(name)


def make_cs(dcc_on=False, cancel_press=None, gear=GearShifter.drive,
            v_ego=0.0, buttons=()):
  """cancel_press: True = rising edge event, False = release edge, None = no event.
  buttons: extra (type, pressed) pairs appended to buttonEvents."""
  btns = []
  if cancel_press is not None:
    btns.append(SimpleNamespace(type=ButtonType.cancel, pressed=cancel_press))
  btns += [SimpleNamespace(type=t, pressed=p) for t, p in buttons]
  return SimpleNamespace(
    cruiseState=SimpleNamespace(enabled=dcc_on),
    buttonEvents=btns,
    gearShifter=gear,
    vEgo=v_ego,
  )


@pytest.fixture
def filt():
  import lka_mode
  return lka_mode.LkaModeFilter(servo=True)


@pytest.fixture
def filt_ns():
  """No stepper servo fitted: LKA has nothing to steer with."""
  import lka_mode
  return lka_mode.LkaModeFilter(servo=False)


class TestNotEngaged:
  def test_no_filtering_when_disengaged(self, filt):
    """Stock NO_ENTRY behavior preserved: cancel press while off is untouched."""
    events = FakeEvents([EventName.buttonCancel, EventName.pedalPressed])
    filt.filter(events, make_cs(dcc_on=False, cancel_press=True), make_cs(), op_enabled=False)
    assert events.events == [EventName.buttonCancel, EventName.pedalPressed]


class TestFreshStartEngage:
  """Entry side: the sub-30 stalk engage gesture must survive stock's
  resumeBlocked guard on a fresh boot, where carState.vCruise is still
  V_CRUISE_UNSET because card.py has never seen an enable edge."""
  SUB30 = 4.0    # m/s, 14 km/h — an intersection
  OVER30 = 10.0  # m/s, 36 km/h — DCC's regime

  def _run(self, filt, *, dcc_on=False, v_ego=SUB30, buttons=(),
           events=(EventName.resumeBlocked,)):
    evs = FakeEvents(events)
    cs = make_cs(dcc_on=dcc_on, v_ego=v_ego, buttons=buttons)
    filt.filter(evs, cs, make_cs(), op_enabled=False)
    return evs.events

  def test_accel_release_below_min_speed_clears_the_block(self, filt):
    assert self._run(filt, buttons=[(ButtonType.accelCruise, False)]) == []

  def test_decel_release_below_min_speed_clears_the_block(self, filt):
    assert self._run(filt, buttons=[(ButtonType.decelCruise, False)]) == []

  def test_press_edge_is_not_an_engage_gesture(self, filt):
    kept = self._run(filt, buttons=[(ButtonType.accelCruise, True)])
    assert kept == [EventName.resumeBlocked]

  def test_resume_is_not_an_engage_gesture(self, filt):
    kept = self._run(filt, buttons=[(ButtonType.resumeCruise, False)])
    assert kept == [EventName.resumeBlocked]

  def test_block_kept_at_dcc_speed(self, filt):
    kept = self._run(filt, v_ego=self.OVER30,
                     buttons=[(ButtonType.accelCruise, False)])
    assert kept == [EventName.resumeBlocked]

  def test_block_kept_while_dcc_is_up(self, filt):
    kept = self._run(filt, dcc_on=True,
                     buttons=[(ButtonType.accelCruise, False)])
    assert kept == [EventName.resumeBlocked]

  def test_only_resume_blocked_is_stripped(self, filt):
    kept = self._run(filt, buttons=[(ButtonType.accelCruise, False)],
                     events=(EventName.wrongGear, EventName.resumeBlocked,
                             EventName.doorOpen))
    assert kept == [EventName.wrongGear, EventName.doorOpen]

  def test_no_button_event_leaves_the_block(self, filt):
    assert self._run(filt) == [EventName.resumeBlocked]


class TestFreshStartEngageMirrorsThePort:
  """The strip must fire on exactly the frames carstate.should_button_enable
  calls an engage gesture. Drift between the two would either resurrect the
  alert or suppress it on frames that are not engage requests."""

  @pytest.fixture
  def port_gate(self, monkeypatch):
    import bmw.carstate as cs_mod
    # should_button_enable reads ButtonType off its module globals; point it at
    # the same identities lka_mode sees through the cereal mock.
    monkeypatch.setattr(cs_mod, 'ButtonType', ButtonType)
    return cs_mod.should_button_enable

  @pytest.mark.parametrize('dcc_on', [False, True])
  @pytest.mark.parametrize('v_ego', [0.0, 4.0, 8.3, 8.4, 10.0])
  @pytest.mark.parametrize('btn', [ButtonType.accelCruise, ButtonType.decelCruise,
                                   ButtonType.resumeCruise, ButtonType.cancel])
  @pytest.mark.parametrize('pressed', [False, True])
  def test_strip_matches_the_engage_gesture(self, filt, port_gate, dcc_on,
                                            v_ego, btn, pressed):
    import lka_mode
    btns = [SimpleNamespace(type=btn, pressed=pressed)]
    # Source 2 only: DCC is off on both edges, so the DCC-rising-edge branch
    # cannot fire and the port gate reduces to the stalk gesture.
    engages = port_gate(btns, dcc_engaged=dcc_on, dcc_engaged_prev=dcc_on,
                        v_ego=v_ego, min_enable_speed=lka_mode.MIN_ENABLE_SPEED,
                        lka_available=True)
    evs = FakeEvents([EventName.resumeBlocked])
    cs = make_cs(dcc_on=dcc_on, v_ego=v_ego, buttons=[(btn, pressed)])
    filt.filter(evs, cs, make_cs(dcc_on=dcc_on), op_enabled=False)
    stripped = EventName.resumeBlocked not in evs.events
    assert stripped == engages

  def test_min_enable_speed_matches_the_car_interface(self):
    import lka_mode
    from bmw.values import CruiseSettings
    assert lka_mode.MIN_ENABLE_SPEED == CruiseSettings.MIN_ENABLE_SPEED_KPH / 3.6


class TestFullMode:
  def test_brake_stripped(self, filt):
    """Brake while FULL must not disengage openpilot (DCC drops on its own → LKA)."""
    events = FakeEvents([EventName.pedalPressed])
    filt.filter(events, make_cs(dcc_on=True), make_cs(), op_enabled=True)
    assert events.events == []

  def test_cancel_press_stripped(self, filt):
    """Stage 1: cancel pressed while DCC on drops only DCC, openpilot stays."""
    events = FakeEvents([EventName.buttonCancel])
    filt.filter(events, make_cs(dcc_on=True, cancel_press=True), make_cs(), op_enabled=True)
    assert events.events == []

  def test_unrelated_events_kept(self, filt):
    events = FakeEvents([EventName.doorOpen, EventName.pedalPressed, EventName.steerSaturated])
    filt.filter(events, make_cs(dcc_on=True), make_cs(), op_enabled=True)
    assert events.events == [EventName.doorOpen, EventName.steerSaturated]


class TestLkaMode:
  def test_stage1_release_edge_does_not_cascade(self, filt):
    """buttonCancel fires again on release, after DCC already dropped — the press
    began in FULL, so the release edge must NOT fully disengage."""
    # press while FULL (stripped)
    filt.filter(FakeEvents([EventName.buttonCancel]),
                make_cs(dcc_on=True, cancel_press=True), make_cs(), op_enabled=True)
    # release arrives after DCC dropped
    events = FakeEvents([EventName.buttonCancel])
    filt.filter(events, make_cs(dcc_on=False, cancel_press=False), make_cs(), op_enabled=True)
    assert events.events == [EventName.gasPressedOverride]

  def test_brake_stripped_in_lka(self, filt):
    events = FakeEvents([EventName.pedalPressed])
    filt.filter(events, make_cs(dcc_on=False), make_cs(), op_enabled=True)
    assert events.events == [EventName.gasPressedOverride]

  def test_stage2_cancel_disengages(self, filt):
    """A new cancel press starting in LKA keeps buttonCancel → USER_DISABLE."""
    # enter LKA via stage-1 press + release
    filt.filter(FakeEvents([EventName.buttonCancel]),
                make_cs(dcc_on=True, cancel_press=True), make_cs(), op_enabled=True)
    filt.filter(FakeEvents([EventName.buttonCancel]),
                make_cs(dcc_on=False, cancel_press=False), make_cs(), op_enabled=True)
    # second, fresh press while in LKA
    events = FakeEvents([EventName.buttonCancel])
    filt.filter(events, make_cs(dcc_on=False, cancel_press=True), make_cs(), op_enabled=True)
    assert events.events == [EventName.buttonCancel, EventName.gasPressedOverride]

  def test_reengage_resets_to_stage1(self, filt):
    """LKA → FULL via resume, then cancel is stage-1 again (stripped)."""
    # in LKA, no press
    filt.filter(FakeEvents([]), make_cs(dcc_on=False), make_cs(), op_enabled=True)
    # DCC re-engaged, cancel pressed → stage 1
    events = FakeEvents([EventName.buttonCancel])
    filt.filter(events, make_cs(dcc_on=True, cancel_press=True), make_cs(), op_enabled=True)
    assert events.events == []


class TestLongitudinalOverride:
  """Route 411 seg 5 (2026-08-19, 09:59:33): a 0.85 g driver brake in LKA
  tripped the latching excessiveActuation soft-disable ("TAKE CONTROL
  IMMEDIATELY"). CC.longActive had stayed True through the braking because
  stripping pedalPressed removed the only event that dropped it on this car,
  so ExcessiveActuationCheck attributed the driver's own deceleration to
  openpilot. ET.OVERRIDE_LONGITUDINAL clears longActive — which is simply the
  truth in LKA, where carcontroller gates every stalk send on DCC."""

  def test_lka_emits_longitudinal_override(self, filt):
    events = FakeEvents([])
    filt.filter(events, make_cs(dcc_on=False), make_cs(), op_enabled=True)
    assert EventName.gasPressedOverride in events.events

  def test_full_mode_keeps_longitudinal_authority(self, filt):
    """DCC on = openpilot really is driving long; the check must stay armed."""
    events = FakeEvents([])
    filt.filter(events, make_cs(dcc_on=True), make_cs(), op_enabled=True)
    assert EventName.gasPressedOverride not in events.events

  def test_disengaged_emits_nothing(self, filt):
    events = FakeEvents([])
    filt.filter(events, make_cs(dcc_on=False), make_cs(), op_enabled=False)
    assert events.events == []

  def test_override_survives_the_strip_pass(self, filt):
    events = FakeEvents([EventName.pedalPressed])
    filt.filter(events, make_cs(dcc_on=False), make_cs(), op_enabled=True)
    assert events.events == [EventName.gasPressedOverride]

  def test_stage2_cancel_still_disengages_with_override_present(self, filt):
    """State.overriding must not shadow USER_DISABLE — stage 2 still works."""
    filt.filter(FakeEvents([]), make_cs(dcc_on=False), make_cs(), op_enabled=True)
    events = FakeEvents([EventName.buttonCancel])
    filt.filter(events, make_cs(dcc_on=False, cancel_press=True), make_cs(), op_enabled=True)
    assert EventName.buttonCancel in events.events
    assert EventName.gasPressedOverride in events.events


class TestGearDisengage:
  """Route 3fb seg 2: Neutral in LKA triggered wrongGear soft-disable (loud
  'Gear not D' countdown). User ruling 2026-08-16: only Drive permits
  engagement — any other definite gear disengages directly, FULL or LKA.
  `unknown` (signal glitch) falls back to stock soft-disable."""

  @pytest.mark.parametrize("gear", [GearShifter.neutral, GearShifter.reverse,
                                    GearShifter.park])
  @pytest.mark.parametrize("dcc_on", [False, True])
  def test_non_drive_gear_disengages_quietly(self, filt, gear, dcc_on):
    events = FakeEvents([EventName.wrongGear])
    filt.filter(events, make_cs(dcc_on=dcc_on, gear=gear),
                make_cs(), op_enabled=True)
    assert EventName.pcmDisable in events.events
    assert EventName.wrongGear not in events.events

  def test_drive_gear_no_disengage(self, filt):
    events = FakeEvents([])
    filt.filter(events, make_cs(dcc_on=False, gear=GearShifter.drive),
                make_cs(), op_enabled=True)
    assert EventName.pcmDisable not in events.events

  def test_unknown_gear_falls_back_to_stock(self, filt):
    """A transient CAN glitch must not instantly disengage — stock wrongGear
    soft-disable handles it with its countdown."""
    events = FakeEvents([EventName.wrongGear])
    filt.filter(events, make_cs(dcc_on=False, gear=GearShifter.unknown),
                make_cs(), op_enabled=True)
    assert EventName.pcmDisable not in events.events
    assert EventName.wrongGear in events.events

  def test_neutral_while_disengaged_untouched(self, filt):
    events = FakeEvents([EventName.wrongGear])
    filt.filter(events, make_cs(dcc_on=False, gear=GearShifter.neutral),
                make_cs(), op_enabled=False)
    assert events.events == [EventName.wrongGear]


class TestLkaUiStatus:
  """LKA border shows the override grey: ui.state_tick sets UIStatus.OVERRIDE."""

  @pytest.fixture(autouse=True)
  def mock_ui_deps(self, monkeypatch):
    for mod in ('raylib_nb', 'fonts', 'openpilot.system.ui.lib.application'):
      monkeypatch.setitem(sys.modules, mod, MagicMock())
    self.ui_status = SimpleNamespace(ENGAGED='engaged', OVERRIDE='override',
                                     DISENGAGED='disengaged')
    self.ui_state = SimpleNamespace(
      engaged=True,
      status=self.ui_status.ENGAGED,
      sm={'carState': SimpleNamespace(cruiseState=SimpleNamespace(enabled=False))},
      CP=SimpleNamespace(flags=1),
    )
    mod = MagicMock()
    mod.ui_state = self.ui_state
    mod.UIStatus = self.ui_status
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.ui_state', mod)
    import importlib.util
    spec = importlib.util.spec_from_file_location(
      'bmw_lka_test_ui_overlay2', os.path.join(_PLUGIN_DIR, 'ui_overlay.py'))
    self.overlay = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(self.overlay)

  def test_lka_sets_override_status(self):
    self.overlay.on_ui_state_tick(None, self.ui_state.sm)
    assert self.ui_state.status == self.ui_status.OVERRIDE

  def test_full_mode_keeps_engaged_status(self):
    self.ui_state.sm['carState'].cruiseState.enabled = True
    self.overlay.on_ui_state_tick(None, self.ui_state.sm)
    assert self.ui_state.status == self.ui_status.ENGAGED

  def test_disengaged_untouched(self):
    self.ui_state.engaged = False
    self.ui_state.status = self.ui_status.DISENGAGED
    self.overlay.on_ui_state_tick(None, self.ui_state.sm)
    assert self.ui_state.status == self.ui_status.DISENGAGED

  def test_no_servo_keeps_engaged_status(self):
    """Route 4ac: no servo, so there is no LKA to show."""
    self.ui_state.CP = SimpleNamespace(flags=4)
    self.overlay.on_ui_state_tick(None, self.ui_state.sm)
    assert self.ui_state.status == self.ui_status.ENGAGED


class TestLkaBadgePredicate:
  @pytest.fixture(autouse=True)
  def bmw_ui_overlay(self, monkeypatch):
    """Load THIS plugin's ui_overlay by path — the flat module name collides
    with other plugins' ui_overlay in sys.modules when the whole suite runs."""
    for mod in ('raylib_nb', 'fonts', 'openpilot.system.ui.lib.application',
                'openpilot.selfdrive.ui.ui_state'):
      monkeypatch.setitem(sys.modules, mod, MagicMock())
    import importlib.util
    spec = importlib.util.spec_from_file_location(
      'bmw_lka_test_ui_overlay', os.path.join(_PLUGIN_DIR, 'ui_overlay.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

  @staticmethod
  def make_ui_state(engaged, dcc_on, flags=1):
    return SimpleNamespace(
      engaged=engaged,
      sm={'carState': SimpleNamespace(cruiseState=SimpleNamespace(enabled=dcc_on))},
      CP=SimpleNamespace(flags=flags),
    )

  def test_active_when_engaged_without_dcc(self, bmw_ui_overlay):
    assert bmw_ui_overlay.lka_active(self.make_ui_state(True, False)) is True

  def test_inactive_when_full_mode(self, bmw_ui_overlay):
    assert bmw_ui_overlay.lka_active(self.make_ui_state(True, True)) is False

  def test_inactive_when_disengaged(self, bmw_ui_overlay):
    assert bmw_ui_overlay.lka_active(self.make_ui_state(False, False)) is False

  def test_inactive_on_error(self, bmw_ui_overlay):
    assert bmw_ui_overlay.lka_active(SimpleNamespace(engaged=True, sm={})) is False

  def test_inactive_without_servo(self, bmw_ui_overlay):
    assert bmw_ui_overlay.lka_active(self.make_ui_state(True, False, flags=4)) is False

  def test_inactive_before_car_params(self, bmw_ui_overlay):
    state = self.make_ui_state(True, False)
    state.CP = None
    assert bmw_ui_overlay.lka_active(state) is False

  def test_servo_flag_matches_the_car_interface(self, bmw_ui_overlay):
    from bmw.values import BmwFlags
    assert bmw_ui_overlay.STEPPER_SERVO_CAN == BmwFlags.STEPPER_SERVO_CAN


class TestNoServo:
  """Route 4ac (2026-10-01, servo unplugged): every DCC drop left openpilot
  in LKA — enabled, grey border, nothing steering. Without a servo, LKA is
  bypassed completely: openpilot follows DCC and disengages the way stock does."""

  def test_dcc_drop_disengages(self, filt_ns):
    events = FakeEvents([])
    filt_ns.filter(events, make_cs(dcc_on=False), make_cs(dcc_on=True), op_enabled=True)
    assert EventName.pcmDisable in events.events

  def test_full_mode_untouched(self, filt_ns):
    events = FakeEvents([EventName.doorOpen])
    filt_ns.filter(events, make_cs(dcc_on=True), make_cs(dcc_on=True), op_enabled=True)
    assert events.events == [EventName.doorOpen]

  def test_brake_disengages(self, filt_ns):
    events = FakeEvents([EventName.pedalPressed])
    filt_ns.filter(events, make_cs(dcc_on=True), make_cs(dcc_on=True), op_enabled=True)
    assert EventName.pedalPressed in events.events

  @pytest.mark.parametrize("pressed", [True, False])
  def test_first_cancel_disengages(self, filt_ns, pressed):
    events = FakeEvents([EventName.buttonCancel])
    filt_ns.filter(events, make_cs(dcc_on=True, cancel_press=pressed),
                   make_cs(dcc_on=True), op_enabled=True)
    assert EventName.buttonCancel in events.events

  def test_no_longitudinal_override(self, filt_ns):
    events = FakeEvents([])
    filt_ns.filter(events, make_cs(dcc_on=False), make_cs(dcc_on=True), op_enabled=True)
    assert EventName.gasPressedOverride not in events.events

  def test_sub30_engage_block_kept(self, filt_ns):
    """No sub-30 stalk engage without a servo, so nothing to unblock."""
    events = FakeEvents([EventName.resumeBlocked])
    cs = make_cs(dcc_on=False, v_ego=5.0, buttons=[(ButtonType.accelCruise, False)])
    filt_ns.filter(events, cs, make_cs(), op_enabled=False)
    assert events.events == [EventName.resumeBlocked]

  def test_non_drive_gear_still_disengages_quietly(self, filt_ns):
    events = FakeEvents([EventName.wrongGear])
    filt_ns.filter(events, make_cs(dcc_on=True, gear=GearShifter.neutral),
                   make_cs(dcc_on=True), op_enabled=True)
    assert EventName.pcmDisable in events.events
    assert EventName.wrongGear not in events.events


class TestServoDetection:
  """selfdrived's hook passes no CarParams; the filter reads them once."""

  @pytest.fixture
  def read(self, monkeypatch):
    import lka_mode
    def _read(flags=None, exc=None):
      def load():
        if exc:
          raise exc
        return SimpleNamespace(flags=flags)
      monkeypatch.setattr(lka_mode, '_load_car_params', load)
      return lka_mode._servo_from_car_params()
    return _read

  def test_servo_flag_set(self, read):
    assert read(flags=1 | 4) is True

  def test_servo_flag_clear(self, read):
    assert read(flags=4) is False

  def test_unreadable_params_mean_no_lka(self, read):
    """Fail toward stock disengagement, never toward a phantom LKA."""
    assert read(exc=RuntimeError('no CarParams')) is False

  def test_servo_flag_matches_the_car_interface(self):
    import lka_mode
    from bmw.values import BmwFlags
    assert lka_mode.STEPPER_SERVO_CAN == BmwFlags.STEPPER_SERVO_CAN

  def test_hook_builds_the_filter_from_car_params(self, monkeypatch):
    import lka_mode
    monkeypatch.setattr(lka_mode, '_filter', None)
    monkeypatch.setattr(lka_mode, '_servo_from_car_params', lambda: False)
    events = FakeEvents([])
    lka_mode.on_events_filter(None, events, make_cs(dcc_on=False), make_cs(dcc_on=True), True)
    assert EventName.pcmDisable in events.events


class TestHookCallback:
  def test_on_events_filter_returns_default(self, monkeypatch):
    import lka_mode
    monkeypatch.setattr(lka_mode, '_filter', None)
    monkeypatch.setattr(lka_mode, '_servo_from_car_params', lambda: True)
    events = FakeEvents([EventName.pedalPressed])
    result = lka_mode.on_events_filter(None, events, make_cs(dcc_on=True), make_cs(), True)
    assert result is None
    assert events.events == []


class TestStartupCruiseCanceled:
  """openpilot 1.0 adds a PERMANENT "Cruise Canceled / Cruise was on at startup" alert (with the
  disengage chime) when cruiseState.enabled is already true on selfdrived's first valid frame.
  On this car cruiseState.enabled is DCC's CruiseActive and openpilot never cancels DCC, so the
  alert is false and must not show, in any LKA state, with or without a servo."""

  @pytest.mark.parametrize('servo', [True, False])
  @pytest.mark.parametrize('op_enabled', [True, False])
  @pytest.mark.parametrize('dcc_on', [True, False])
  def test_stripped_in_every_state(self, servo, op_enabled, dcc_on):
    import lka_mode
    f = lka_mode.LkaModeFilter(servo=servo)
    evs = FakeEvents([EventName.startupCruiseCanceled])
    f.filter(evs, make_cs(dcc_on=dcc_on, v_ego=20.0), make_cs(), op_enabled=op_enabled)
    assert EventName.startupCruiseCanceled not in evs.events

  def test_other_events_are_left_alone(self, filt):
    evs = FakeEvents([EventName.startupCruiseCanceled, EventName.doorOpen, EventName.steerSaturated])
    filt.filter(evs, make_cs(dcc_on=True, v_ego=20.0), make_cs(), op_enabled=False)
    assert evs.events == [EventName.doorOpen, EventName.steerSaturated]

  def test_all_copies_are_stripped(self, filt):
    evs = FakeEvents([EventName.startupCruiseCanceled, EventName.startupCruiseCanceled])
    filt.filter(evs, make_cs(dcc_on=True, v_ego=20.0), make_cs(), op_enabled=False)
    assert evs.events == []

  def test_hook_entry_point_strips_it(self, monkeypatch):
    import lka_mode
    monkeypatch.setattr(lka_mode, '_filter', lka_mode.LkaModeFilter(servo=True))
    evs = FakeEvents([EventName.startupCruiseCanceled])
    assert lka_mode.on_events_filter('d', evs, make_cs(dcc_on=True), make_cs(), True) == 'd'
    assert evs.events == []

  def test_no_startup_event_no_change(self, filt):
    evs = FakeEvents([EventName.doorOpen])
    filt.filter(evs, make_cs(), make_cs(), op_enabled=False)
    assert evs.events == [EventName.doorOpen]
