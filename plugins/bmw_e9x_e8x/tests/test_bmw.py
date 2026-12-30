"""Tests for BMW E9x/E8x plugin — VIN detection, CAN checksums, DBC paths, resume button."""
import pytest
from unittest.mock import MagicMock
import importlib
import sys
import os

# Add plugin dir to path so bmw package is importable
_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

from test_helpers import make_cereal_mocks, install_all_mocks


@pytest.fixture(autouse=True)
def mock_opendbc(monkeypatch):
  """Mock opendbc and cereal imports so tests run without openpilot installed."""
  install_all_mocks(monkeypatch)


# ============================================================
# VIN Detection
# ============================================================

class TestVINDetection:
  def _get_match_fn(self):
    import importlib
    import bmw.values as mod
    importlib.reload(mod)
    return mod.match_fw_to_car_fuzzy

  def test_e90_vin(self, mock_opendbc):
    match = self._get_match_fn()
    # Real E90 VIN — model code PH1 at positions 4-6
    result = match({}, 'LBVPH18059SC20723', {})
    assert result == {'BMW_E90'}

  def test_e82_vin(self, mock_opendbc):
    match = self._get_match_fn()
    result = match({}, 'WBAUF1C50BVM12345', {})
    assert result == {'BMW_E82'}

  def test_all_e90_codes(self, mock_opendbc):
    match = self._get_match_fn()
    e90_codes = ['PH1', 'PH2', 'PK1', 'PK2', 'PM1', 'PM2', 'PN1']
    for code in e90_codes:
      vin = f'LBV{code}8059SC20723'
      result = match({}, vin, {})
      assert result == {'BMW_E90'}, f"Failed for model code {code}"

  def test_all_e82_codes(self, mock_opendbc):
    match = self._get_match_fn()
    e82_codes = ['UF1', 'UF2', 'UH1']
    for code in e82_codes:
      vin = f'WBA{code}C50BVM12345'
      result = match({}, vin, {})
      assert result == {'BMW_E82'}, f"Failed for model code {code}"

  def test_unknown_model_code(self, mock_opendbc):
    match = self._get_match_fn()
    result = match({}, 'WBAXX1C50BVM12345', {})
    assert result == set()

  def test_empty_vin(self, mock_opendbc):
    match = self._get_match_fn()
    assert match({}, '', {}) == set()
    assert match({}, None, {}) == set()

  def test_short_vin(self, mock_opendbc):
    match = self._get_match_fn()
    assert match({}, 'LBVPH', {}) == set()

  def test_offline_fw_filtering(self, mock_opendbc):
    """When offline_fw_versions provided, only return if model is in it."""
    match = self._get_match_fn()
    # E90 detected but not in offline versions
    result = match({}, 'LBVPH18059SC20723', {'BMW_E82': {}})
    assert result == set()
    # E90 detected and in offline versions
    result = match({}, 'LBVPH18059SC20723', {'BMW_E90': {}})
    assert result == {'BMW_E90'}


# ============================================================
# CAN Checksums
# ============================================================

class TestCANChecksums:
  def _get_checksums(self):
    from bmw.bmwcan import calc_checksum_8bit, calc_checksum_cruise
    return calc_checksum_8bit, calc_checksum_cruise

  def test_checksum_8bit_zero_data(self, mock_opendbc):
    calc_8bit, _ = self._get_checksums()
    result = calc_8bit(bytearray([0, 0, 0, 0]), 0)
    assert result == 0

  def test_checksum_8bit_with_msg_id(self, mock_opendbc):
    calc_8bit, _ = self._get_checksums()
    # msg_id 0xA8 with zero data
    result = calc_8bit(bytearray([0, 0, 0, 0]), 0xA8)
    assert result == 0xA8

  def test_checksum_8bit_overflow_wraps(self, mock_opendbc):
    calc_8bit, _ = self._get_checksums()
    # 0xFF * 4 = 0x3FC, msg_id = 0 → (0xFC + 0x03) & 0xFF = 0xFF
    result = calc_8bit(bytearray([0xFF, 0xFF, 0xFF, 0xFF]), 0)
    assert result == 0xFF

  def test_checksum_8bit_carry(self, mock_opendbc):
    calc_8bit, _ = self._get_checksums()
    # Test carry from upper byte: sum > 0xFF
    result = calc_8bit(bytearray([0x80, 0x80]), 0)
    assert result == (0x00 + 0x01) & 0xFF  # 0x100 → carry 1 + 0x00 = 1
    assert result == 1

  def test_checksum_cruise_uses_zero_init(self, mock_opendbc):
    calc_8bit, calc_cruise = self._get_checksums()
    data = bytearray([0x10, 0x20, 0x30])
    assert calc_cruise(data) == calc_8bit(data, 0)

  def test_checksum_8bit_deterministic(self, mock_opendbc):
    calc_8bit, _ = self._get_checksums()
    data = bytearray([0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE])
    r1 = calc_8bit(data, 0xA8)
    r2 = calc_8bit(data, 0xA8)
    assert r1 == r2


# ============================================================
# Steering / Cruise Enums
# ============================================================

class TestEnums:
  def test_steering_modes(self, mock_opendbc):
    from bmw.bmwcan import SteeringModes
    assert SteeringModes.Off.value == 0
    assert SteeringModes.TorqueControl.value == 1
    assert SteeringModes.AngleControl.value == 2
    assert SteeringModes.SoftOff.value == 3

  def test_cruise_stalk_values(self, mock_opendbc):
    from bmw.bmwcan import CruiseStalk
    expected = {'plus1', 'plus5', 'minus1', 'minus5', 'cancel', 'resume', 'cancel_lever_up'}
    actual = {s.value for s in CruiseStalk}
    assert actual == expected


# ============================================================
# DBC Path Resolution
# ============================================================

class TestDBCPaths:
  def test_dbc_dict_has_all_buses(self, mock_opendbc):
    """All Bus entries (pt, chassis, body, alt) resolve to plugin-local DBC files."""
    import importlib
    import bmw.values as mod
    importlib.reload(mod)
    assert os.path.isabs(mod.PLUGIN_DBC_DIR)
    dbc_dict = mod.BmwPlatformConfig([], mod.CarSpecs()).dbc_dict
    for bus_key in ['pt', 'chassis', 'body', 'alt']:
      bus_val = getattr(mod.Bus, bus_key) if hasattr(mod.Bus, bus_key) else bus_key
      path = dbc_dict.get(bus_val)
      if path is None:
        path = dbc_dict.get({'pt': 0, 'chassis': 1, 'body': 2, 'alt': 3}[bus_key])
      assert path is not None, f"Bus.{bus_key} not in dbc_dict"
      assert mod.PLUGIN_DBC_DIR in path, f"Bus.{bus_key} path not in plugin dir: {path}"

  def test_ocelot_controls_dbc_exists(self, mock_opendbc):
    """ocelot_controls.dbc exists in plugin dbc directory."""
    import importlib
    import bmw.values as mod
    importlib.reload(mod)
    ocelot_path = os.path.join(mod.PLUGIN_DBC_DIR, 'ocelot_controls.dbc')
    assert os.path.exists(ocelot_path), f"Missing: {ocelot_path}"

  def test_bmw_dbc_exists(self, mock_opendbc):
    """bmw_e9x_e8x.dbc exists in plugin dbc directory."""
    import importlib
    import bmw.values as mod
    importlib.reload(mod)
    bmw_path = os.path.join(mod.PLUGIN_DBC_DIR, 'bmw_e9x_e8x.dbc')
    assert os.path.exists(bmw_path), f"Missing: {bmw_path}"


# ============================================================
# Platform Config
# ============================================================

class TestPlatformConfig:
  def test_controller_params(self, mock_opendbc):
    from bmw.values import CarControllerParams
    p = CarControllerParams(None)
    assert p.STEER_MAX == 12
    assert p.STEER_STEP == 1
    assert p.STEER_DELTA_UP == 0.1
    assert p.STEER_DELTA_DOWN == 0.1

  def test_bmw_flags(self, mock_opendbc):
    from bmw.values import BmwFlags
    # Flags are distinct powers of 2
    assert BmwFlags.STEPPER_SERVO_CAN == 1
    assert BmwFlags.NORMAL_CRUISE_CONTROL == 2
    assert BmwFlags.DYNAMIC_CRUISE_CONTROL == 4
    # Can combine flags
    combined = BmwFlags.STEPPER_SERVO_CAN | BmwFlags.DYNAMIC_CRUISE_CONTROL
    assert BmwFlags.STEPPER_SERVO_CAN in combined
    assert BmwFlags.NORMAL_CRUISE_CONTROL not in combined

  def test_can_bus_assignments(self, mock_opendbc):
    from bmw.values import CanBus
    assert CanBus.PT_CAN == 0
    assert CanBus.SERVO_CAN == 1
    assert CanBus.F_CAN == 1
    assert CanBus.AUX_CAN == 2


# ============================================================
# Resume Button Logic
# ============================================================

class TestResumeButton:
  """Test resume button: short press disengaged = resume, short press engaged = toggle speed limit, long press = gap adjust."""

  @pytest.fixture(autouse=True)
  def _cereal_mocks(self, monkeypatch):
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _classify_release(self, cruise_state_enabled, hold_frames):
    """Classify what a resume button release should do given state."""
    from bmw.carstate import RESUME_LONG_PRESS_FRAMES
    if hold_frames >= RESUME_LONG_PRESS_FRAMES:
      return 'gapAdjust'
    elif cruise_state_enabled:
      return 'speed_limit_toggle'
    else:
      return 'resume'

  def test_short_press_disengaged_emits_resume(self):
    assert self._classify_release(cruise_state_enabled=False, hold_frames=1) == 'resume'

  def test_short_press_engaged_toggles_speed_limit(self):
    assert self._classify_release(cruise_state_enabled=True, hold_frames=1) == 'speed_limit_toggle'

  def test_long_press_emits_gap_adjust(self):
    from bmw.carstate import RESUME_LONG_PRESS_FRAMES
    assert self._classify_release(cruise_state_enabled=True, hold_frames=RESUME_LONG_PRESS_FRAMES + 5) == 'gapAdjust'

  def test_long_press_disengaged_emits_gap_adjust(self):
    from bmw.carstate import RESUME_LONG_PRESS_FRAMES
    assert self._classify_release(cruise_state_enabled=False, hold_frames=RESUME_LONG_PRESS_FRAMES) == 'gapAdjust'

  def test_toggle_sends_bus_command(self):
    """Toggle sends plugin bus command without crashing."""
    from bmw.carstate import toggle_speed_limit_confirm
    import bmw.carstate as cs
    cs._sl_pub = None  # reset lazy init
    toggle_speed_limit_confirm()  # Should not raise (bus may not be available)


# ============================================================
# Steer Fault Debounce
# ============================================================

class TestSteerFaultDebounce:
  """steerFaultTemporary should only be True after >=10 consecutive fault frames.

  The debounce logic in carstate.py:
    self.steer_fault_counter = self.steer_fault_counter + 1 if raw_fault else 0
    ret.steerFaultTemporary = self.steer_fault_counter >= 10
  """

  def _simulate(self, fault_sequence):
    """Simulate fault frames, return (counter, would_trigger) after each."""
    counter = 0
    results = []
    for raw_fault in fault_sequence:
      counter = counter + 1 if raw_fault else 0
      results.append((counter, counter >= 10))
    return results

  def test_transient_fault_suppressed(self):
    """9 consecutive fault frames should NOT trigger."""
    results = self._simulate([True] * 9)
    assert results[-1] == (9, False)

  def test_sustained_fault_triggers(self):
    """10 consecutive fault frames should trigger."""
    results = self._simulate([True] * 10)
    assert results[-1] == (10, True)

  def test_counter_resets_on_clear(self):
    """Counter resets to 0 when fault clears."""
    results = self._simulate([True] * 8 + [False])
    assert results[-1] == (0, False)

  def test_intermittent_fault_resets(self):
    """7 on, 1 off, 7 on should not trigger."""
    results = self._simulate([True] * 7 + [False] + [True] * 7)
    assert results[-1] == (7, False)


# ============================================================
# Engagement (update_button_enable)
# ============================================================

class TestButtonEnable:
  """How openpilot engages on this car.

  Despite the name, update_button_enable() IGNORED its buttonEvents argument
  and fired purely on the DCC ENGAGEMENT rising edge — which is why every
  gesture that brings DCC up (plus, minus, AND resume) engages openpilot.

  Below DCC's 30 km/h floor that edge never arrives, so openpilot could not
  engage at all down there. User ruling 2026-08-20: below minEnableSpeed the
  stalk itself is the engage control, matching the panda's stalk latch
  (bmw.h mask 0x0F — plus/minus only, resume excluded).
  """

  MIN_ENABLE = 30 / 3.6

  @pytest.fixture(autouse=True)
  def _cereal_mocks(self, monkeypatch):
    """bmw.carstate imports cereal.messaging at module scope."""
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _call(self, events=(), *, dcc_now=False, dcc_prev=False, v_ego=0.0, lka=True):
    from bmw.carstate import should_button_enable
    return should_button_enable(list(events), dcc_engaged=dcc_now,
                                dcc_engaged_prev=dcc_prev, v_ego=v_ego,
                                min_enable_speed=self.MIN_ENABLE, lka_available=lka)

  def _btn(self, btype, pressed):
    from types import SimpleNamespace
    return SimpleNamespace(type=btype, pressed=pressed)

  def _stalk(self, pressed=False, kind='accelCruise'):
    import bmw.carstate as cs
    return [self._btn(getattr(cs.ButtonType, kind), pressed)]

  # --- existing behaviour: DCC drives engagement -------------------------
  def test_dcc_rising_edge_engages(self):
    assert self._call(dcc_now=True, dcc_prev=False, v_ego=15.0) is True

  def test_dcc_steady_does_not_engage(self):
    assert self._call(dcc_now=True, dcc_prev=True, v_ego=15.0) is False

  def test_dcc_off_at_speed_does_not_engage(self):
    """Above minEnableSpeed the stalk is NOT an engage source — DCC will come
    up on its own and its rising edge handles it."""
    assert self._call(self._stalk(), v_ego=15.0) is False

  # --- new: stalk engages LKA below DCC's floor --------------------------
  def test_stalk_release_engages_below_min_speed(self):
    for kind in ('accelCruise', 'decelCruise'):
      assert self._call(self._stalk(kind=kind), v_ego=5.5) is True, kind

  def test_stalk_press_does_not_engage(self):
    """Release edge only — mirrors opendbc's own enable convention."""
    assert self._call(self._stalk(pressed=True), v_ego=5.5) is False

  def test_resume_does_not_engage_below_min_speed(self):
    """Ruling A: resume stays out of the engage set, matching the panda mask."""
    assert self._call(self._stalk(kind='resumeCruise'), v_ego=5.5) is False

  def test_cancel_does_not_engage(self):
    assert self._call(self._stalk(kind='cancel'), v_ego=5.5) is False

  def test_no_stalk_events_does_not_engage(self):
    assert self._call(v_ego=5.5) is False

  # --- no servo: no LKA, so no sub-30 engage ----------------------------
  def test_stalk_does_not_engage_without_servo(self):
    """Route 4ac: without a servo there is no LKA to engage into."""
    for kind in ('accelCruise', 'decelCruise'):
      assert self._call(self._stalk(kind=kind), v_ego=5.5, lka=False) is False, kind

  def test_dcc_rising_edge_engages_without_servo(self):
    assert self._call(dcc_now=True, dcc_prev=False, v_ego=15.0, lka=False) is True

  def test_stalk_ignored_below_min_speed_while_dcc_already_on(self):
    """Setpoint adjustment with DCC somehow live below the floor is not an
    engage request."""
    assert self._call(self._stalk(), dcc_now=True, dcc_prev=True, v_ego=5.5) is False


# ============================================================
# Cruise stalk burst counter (0x194)
# ============================================================


def _steps_within_bursts(sent, gap=0.12):
  """Counter deltas between consecutive frames of the SAME burst.

  Across bursts the sequence is deliberately resynced from RX — that is what the
  handoff latch is for, and treating a resync as a rollback is a measurement
  error, not a fault. Commanding became intermittent once the law started
  deciding once per SZL slot, so the old whole-stream version began reporting
  those resyncs as counter jumps.
  """
  out = set()
  for i in range(len(sent) - 1):
    if sent[i + 1][0] - sent[i][0] <= gap:
      out.add((sent[i + 1][1] - sent[i][1]) % 15)
  return out

def _make_cc():
  """A DCC-on-F-CAN CarController with the servo path off, freshly reloaded so
  module constants are pristine. Returns (controller, module)."""
  import bmw.carcontroller as mod
  importlib.reload(mod)
  from bmw.values import BmwFlags
  CP = MagicMock()
  CP.flags = BmwFlags.DYNAMIC_CRUISE_CONTROL   # cruise on F-CAN, servo path off
  CP.minEnableSpeed = 30 / 3.6
  return mod.CarController({0: 'bmw_e9x_e8x'}, CP), mod


class TestCruiseBurstCounter:
  """The 0x194 stream DCC ends up with must step by exactly +1. DCC suppresses
  SZL's frame by timing (ours lands a few ms ahead of it), not by comparing
  counters, and a stream that keeps breaking +1 is what stores 5ECE. DESIGN.md:
  "How DCC accepts 0x194".

  During a burst our own sequence runs ahead of SZL's. The hazard is the
  handoff back: once we fall silent long enough for SZL's idle
  frame to be accepted, DCC's accepted counter is SZL's again, and resuming on
  our own stale sequence is a rollback.

  Regression: BURST_LIVE_WINDOW (0.5 s) is longer than SZL's 200 ms idle slot,
  so a 200-500 ms pause used to resume mid-sequence. Measured on route 444:
  14 rollbacks in 4 minutes, e.g. a 280 ms pause where SZL had reached 9 and we
  resumed at 3 (delta 9).
  """

  SZL_TICK = 0.2      # stock idle cadence
  STEP = 0.01         # control loop

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _replay(self, phases):
    """phases: list of (duration_s, accel, v_target, human_pressing).
    Returns the interleaved bus as [(t, 'SZL'|'OP', counter), ...].

    The setpoint responds — one step per SZL slot, read back at the slot — since
    the law decides once per slot and discounts what it has already asked for
    against the reading; a pinned setpoint makes it fall silent."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()
    events, t, szl = [], 0.0, 0
    sp_kmh, slot_acts = 24.5 * 3.6, set()
    for dur, accel, v_target, human in phases:
      elapsed = 0.0
      for _ in range(int(round(dur / self.STEP))):
        t += self.STEP
        elapsed += self.STEP
        if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
          szl = (szl + 1) % 15
          events.append((t, 'SZL', szl))
          if 'minus5' in slot_acts:
            sp_kmh = mod.minus5_landing_kmh(sp_kmh)
          elif 'minus1' in slot_acts:
            sp_kmh -= 1.0
          elif 'plus1' in slot_acts:
            sp_kmh += 1.0
          slot_acts = set()
        CS = make_stalk_carstate(szl, setpoint=sp_kmh / 3.6, human_pressing=human)
        CC = make_stalk_carcontrol(accel, v_target + accel * elapsed)
        _, sends = cc.update(CC, CS, int(round(t * 1e9)))
        for addr, dat, _bus in sends:
          if addr == 404:
            events.append((t, 'OP', dat[1] & 0xF))
            slot_acts |= {n for b, n in enumerate(('plus1', 'plus5', 'minus1', 'minus5'))
                          if dat[2] & (1 << b)}
    return events

  def _resume_delta(self, pause_s, human=False):
    """Burst, then pause, then command again. Returns the first resumed frame's
    counter delta from the last frame DCC actually took.

    DCC suppresses an SZL frame by TIMING when one of ours lands just ahead of
    it, and the surviving stream must step exactly +1. So an SZL frame survives
    only if we sent nothing in the PRE_TICK_LEAD before it. If the pause is
    shorter than the trailing overwrite, we never fall silent and the resume
    simply continues our own sequence; if it is longer, SZL takes the counter
    back and the resume has to resync to it."""
    idle    = (1.0,  0.0, 24.0, False)    # anchor SZL phase, nothing commanded
    # -0.75, not -0.8: at MINUS5_HARD_ASK (-0.8) rule A lands a deep minus5 and
    # there is nothing left to resume; this test is about the counter handoff.
    burst   = (0.25, -0.75, 22.0, False)  # decel burst
    # v_target held at the burst's level: back up at 24 the restore branch
    # would walk the lowered setpoint back with plus1 and there is no pause.
    pause   = (pause_s, 0.0, 22.0, human) # deadzone / driver on the stalk
    resume  = (0.20, -0.75, 22.0, False)
    events = self._replay([idle, burst, pause, resume])
    lead = 0.015 + self.STEP / 2
    surviving = [e for i, e in enumerate(events)
                 if e[1] == 'OP' or not any(o[1] == 'OP' and 0 <= e[0] - o[0] <= lead
                                            for o in events[max(0, i - 4):i])]
    t_resume = 1.25 + pause_s + self.STEP / 2
    i = next(i for i, e in enumerate(surviving) if e[1] == 'OP' and e[0] > t_resume)
    return (surviving[i][2] - surviving[i - 1][2]) % 15

  @pytest.mark.parametrize('pause_ms', [210, 250, 280, 300, 350, 400, 450])
  def test_resume_within_burst_live_window_is_forward(self, pause_ms):
    """The regression: pauses shorter than BURST_LIVE_WINDOW but longer than
    SZL's idle slot must still resync, not resume the stale sequence."""
    delta = self._resume_delta(pause_ms / 1000.0)
    assert delta == 1, f"counter broke +1 after {pause_ms} ms pause: delta={delta}"

  def test_resume_after_long_pause_is_forward(self):
    """The path BURST_LIVE_WINDOW already covered stays correct."""
    assert self._resume_delta(0.60) == 1

  def test_resume_after_driver_stalk_press_is_forward(self):
    """We yield the bus to the driver, so DCC follows SZL — resync on resume."""
    assert self._resume_delta(0.30, human=True) == 1

  def test_counter_advances_by_one_within_a_burst(self):
    """The handoff latch must not fire during a live burst: our frames still
    have to be a contiguous +1 sequence, or the overwrite stops outrunning SZL."""
    # accel chosen so the setpoint error stays under one minus5 landing: that
    # keeps this on minus1, the sustained command. minus5 releases after two
    # frames, so it is no longer a burst at all.
    events = self._replay([(1.0, 0.0, 24.0, False), (1.00, -0.3, 23.0, False)])
    ours = [(t, c) for (t, w, c) in events if w == 'OP']
    assert len(ours) > 15, f"expected a sustained burst, got {len(ours)} frames"
    for (t0, prev), (t1, nxt) in zip(ours, ours[1:]):
      if t1 - t0 > 0.12:
        continue            # a new burst resyncs from RX, by design
      assert (nxt - prev) % 15 == 1, f"burst counter jumped {prev} -> {nxt}"


class TestSetpointBias:
  """Accel-derived setpoint: ask DCC for the gap the demand needs.

  Before this, the setpoint was driven to v_target and stopped there. That gate
  is a clamp, not a rate limit: measured over routes 452 + 453 the setpoint
  reached it in a median of 0.00 s, so no choice of step size or cadence could
  buy authority, and the closed loop delivered a_ego = 0.611 * a_cmd. The plant
  is linear and symmetric (0.0935 m/s² per km/h of gap on the decel side,
  0.0912 on the accel side), so ask for the gap the demand actually needs.

  The invariants worth holding onto:
    - the braking bias only deepens the target: while braking is latched it is
      at or below v_target;
    - outside a braking episode the target is v_target, lifted while
      accelerating to the gap that delivers aTarget (0.11.2). The lift needs
      vTarget ahead of the car, so the planner still decides whether to
      accelerate; while it does, the setpoint can sit above the driver's set
      speed, and a vTarget below the car latches braking to bring it back;
    - counter steps stay +1 (the 5ECE/CD95 axis);
    - every downward bias is repaid, with plus1 (plus5 is never sent).
  """

  SZL_TICK = 0.2
  STEP = 0.01
  KPH = 1 / 3.6
  @staticmethod
  def _sim_minus5(sp_kmh):
    """What DCC really does on minus5: snap down to the next multiple of 10
    strictly below, on the CLUSTER value. Exact on 54 of 54 measured landings.
    The harnesses model this rather than a fixed drop, because the drop is
    1-10 km/h depending only on where the setpoint already sits."""
    raw = round(sp_kmh + 2)
    return 10 * ((raw - 1) // 10) - 2

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  ACTION = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}

  def _run(self, accel, v_ego_kmh=86.0, setpoint_kmh=86.0, v_target_kmh=None,
           dur=1.2, v_target_rate=None):
    """Hold one steady operating point and report what we transmit.

    Returns (set of action names emitted, set of counter steps, median TX
    interval in ms). v_target defaults to v_ego so v_error sits at zero — the
    case the old v_error gate silently dropped.
    """
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = _make_cc()

    v_ego = v_ego_kmh * self.KPH
    setpoint = setpoint_kmh * self.KPH
    v_target = (v_ego_kmh if v_target_kmh is None else v_target_kmh) * self.KPH

    t, szl, sent = 0.0, 0, []
    # v_target ramps at the demanded accel. The concordance gate differentiates
    # vTarget over DV_WINDOW, so a harness that holds it flat reports no trend
    # and the braking latch can never engage — the trace has to be consistent.
    #
    # The setpoint has to respond too: the law decides once per SZL slot and
    # discounts what it has already asked for against the setpoint it reads
    # back, so pinning cruiseState.speed makes it fall silent. DCC applies one
    # burst's measured yield per slot (minus1 1 km/h, minus5 10) and 0x193
    # reports it back at 5 Hz.
    sp_true = setpoint
    sp_obs = sp_true
    slot_acts, tobs = set(), 0.0
    YIELD = {'minus1': -1.0, 'plus1': 1.0, 'plus5': 5.0}
    settle_vt = v_target if v_target_kmh is not None else v_ego
    for phase_dur, a, vt0 in [(1.0, 0.0, settle_vt), (dur, accel, v_target)]:
      elapsed = 0.0
      for _ in range(int(round(phase_dur / self.STEP))):
        t += self.STEP
        elapsed += self.STEP
        vt = vt0 + (a if v_target_rate is None else v_target_rate) * elapsed
        if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
          szl = (szl + 1) % 15
          for name in ('minus5', 'minus1', 'plus5', 'plus1'):
            if name in slot_acts:
              if name == 'minus5':
                sp_true = max(0.0, self._sim_minus5(sp_true / self.KPH) * self.KPH)
              else:
                sp_true = max(0.0, sp_true + YIELD[name] * self.KPH)
              break
          slot_acts = set()
        if t - tobs >= 0.20:
          tobs, sp_obs = t, sp_true
        _, msgs = cc.update(make_stalk_carcontrol(a, vt),
                            make_stalk_carstate(szl, v_ego=v_ego, setpoint=sp_obs),
                            int(round(t * 1e9)))
        for addr, dat, _bus in msgs:
          if addr == 404:
            slot_acts |= {self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)}
            if t > 1.0:
              sent.append((t, dat[1] & 0xF, dat[2]))
    acts = {self.ACTION[b] for _, _, a2 in sent for b in self.ACTION if a2 & (1 << b)}
    steps = _steps_within_bursts(sent)
    import statistics
    iv = (statistics.median((sent[i + 1][0] - sent[i][0]) * 1000
                            for i in range(len(sent) - 1)) if len(sent) > 1 else None)
    return acts, steps, iv

  # ---- the target itself -------------------------------------------------

  def test_sp_target_is_vego_plus_bias_on_decel(self):
    """a_cmd -0.6 at K_DCC 0.12 wants a 5 km/h gap, so a setpoint 5 km/h under
    vEgo."""
    import bmw.carcontroller as mod
    assert -0.6 / mod.K_DCC == pytest.approx(-5.0)

  def test_bias_is_capped(self):
    import bmw.carcontroller as mod
    assert max(-3.0 / mod.K_DCC, -mod.SETPOINT_BIAS_MAX) == -mod.SETPOINT_BIAS_MAX
    assert mod.SETPOINT_BIAS_MAX == 12.0

  def test_k_dcc_is_conservative_vs_measured_plant(self):
    """Stiffer than the measured 0.0935, so every ask lands shallow of the plant
    and never overshoots it. 0.12 (~22% shallow) is the comfort setting."""
    import bmw.carcontroller as mod
    assert 0.75 < 0.0935 / mod.K_DCC < 1.0

  # ---- decel side --------------------------------------------------------

  def test_commands_decel_when_v_error_is_zero(self):
    """The band the old v_error gate threw away: at the set speed, planner
    asking for -0.5. It blocked 51% of the a_cmd -0.4..-0.3 samples."""
    acts, _, _ = self._run(accel=-0.5)
    assert acts & {'minus1', 'minus5'}, acts

  def test_no_command_when_setpoint_already_deep_enough(self):
    """Deadzone: setpoint 6 km/h under vEgo already covers a -0.5 ask."""
    acts, _, _ = self._run(accel=-0.5, setpoint_kmh=81.0, v_target_rate=0.0)
    assert 'minus1' not in acts and 'minus5' not in acts, acts

  def test_deeper_demand_reopens_commanding(self):
    acts, _, _ = self._run(accel=-1.1, setpoint_kmh=80.0)
    assert acts & {'minus1', 'minus5'}, acts

  def test_big_error_picks_minus5(self):
    """minus5's measured yield is 10 km/h, so it is the right tool only when
    that much setpoint is owed. Closed-loop bench: firing it at err >= 5 lifts
    delivered decel from 50% to 68% of demand."""
    acts, _, _ = self._run(accel=-1.2, v_ego_kmh=86.0, setpoint_kmh=90.0)
    assert 'minus5' in acts, acts

  def test_minus5_landing_is_the_next_multiple_of_ten_below(self):
    """minus5 does not subtract a fixed amount — it snaps the setpoint down to
    the next multiple of 10 strictly below, on the CLUSTER value. These pairs
    are measured landings from routes 454/455/459/45b (54 of 54 exact)."""
    import bmw.carcontroller as mod
    off = mod.STEP5_GRID_PHASE
    for before_cluster, after_cluster in [(70, 60), (71, 70), (77, 70), (55, 50),
                                          (65, 60), (101, 100), (94, 90),
                                          (68, 60), (54, 50), (60, 50)]:
      got = mod.minus5_landing_kmh(before_cluster - off)
      assert got == after_cluster - off, (before_cluster, after_cluster, got + off)

  def test_grid_phase_is_independent_of_the_display_offset(self):
    """STEP5_GRID_PHASE and CruiseSettings.CLUSTER_OFFSET are both 2 today and
    must stay separate. The first decides where minus5 actually lands and the
    overshoot guard is built on it; the second only shifts vEgoCluster and
    speedCluster for the display. Retuning the display must not silently move
    the control grid."""
    import bmw.carcontroller as mod
    from bmw.values import CruiseSettings
    before = [mod.minus5_landing_kmh(v) for v in range(60, 100)]
    real = CruiseSettings.CLUSTER_OFFSET
    try:
      CruiseSettings.CLUSTER_OFFSET = real + 5
      after = [mod.minus5_landing_kmh(v) for v in range(60, 100)]
    finally:
      CruiseSettings.CLUSTER_OFFSET = real
    assert before == after, "the display offset moved the landing grid"

  def test_minus5_only_fires_when_it_lands_at_or_above_the_target(self):
    """The overshoot guard is exact, not a threshold: minus5 is used precisely
    when its landing point does not go past the target. Same demand, same error
    size — only the grid position differs.

    accel -0.25 -> bias 2.5 km/h -> sp_target = vEgo - 2.5.
    """
    # vEgo 86 -> target 83.5. Setpoint 88 (cluster 90) lands on cluster 80,
    # i.e. 78 — well past the target, so minus5 must NOT be used.
    acts, _, _ = self._run(accel=-0.25, v_ego_kmh=86.0, setpoint_kmh=88.0)
    assert 'minus5' not in acts, acts
    # vEgo 86 -> target 83.5. Setpoint 92 (cluster 94) lands on cluster 90,
    # i.e. 88 — still above the target, so minus5 fits and should be used.
    acts, _, _ = self._run(accel=-0.25, v_ego_kmh=86.0, setpoint_kmh=92.0)
    assert 'minus5' in acts, acts

  def test_pending_is_credited_the_real_drop_not_a_constant(self):
    """The ledger books what minus5 will actually take, which is the distance
    to the landing point and varies 1-10 km/h with the grid position. Booking a
    constant would understate the remaining error on a small drop (a silent
    law) and overstate it on a large one (a second burst too early)."""
    import bmw.carcontroller as mod
    cc, _ = self._fresh_cc()
    # setpoint 92 -> cluster 94 -> lands on cluster 90, i.e. 88. Drop is 4.
    land = mod.minus5_landing_kmh(92.0)
    assert land == 88.0, land
    # Stop after exactly one booked decision. The concordance latch needs
    # DV_WINDOW of vTarget history first, so the first decel decision lands at
    # t = 0.4 s and the next at 0.6; 45 frames sits between them. Run longer
    # and the next slot correctly adds a minus1 on top of the remaining error.
    acts, _, _, _ = self._hold(cc, -0.25, 92.0, 0.0, 45, v_ego_kmh=86.0)
    assert 'minus5' in acts, acts
    assert cc.setpoint_pending == pytest.approx(92.0 - land, abs=0.01), (
      f"credited {cc.setpoint_pending:.1f}, real drop {92.0 - land:.1f}")

  def test_minus5_never_overshoots_whatever_the_grid_position(self):
    """Sweep the setpoint across a whole grid period. Whenever minus5 is used,
    its landing point must be at or above the target — for every phase."""
    import bmw.carcontroller as mod
    for setpoint in [86.0 + d for d in range(0, 10)]:
      acts, _, _ = self._run(accel=-0.25, v_ego_kmh=86.0, setpoint_kmh=setpoint)
      if 'minus5' in acts:
        land = mod.minus5_landing_kmh(setpoint)
        assert land >= 86.0 - 2.5 - 0.01, (setpoint, land)

  def _fresh_cc(self):
    return _make_cc()

  def _hold(self, cc, accel, setpoint_kmh, t0, n, v_ego_kmh=86.0, vt_slope=-1.0,
            respond=False):
    """Hold one operating point for n frames and report which actions went out.
    vTarget slides at vt_slope km/h/s so the concordance gate sees a real trend.
    With respond=True the setpoint answers at DCC's one-yield-per-slot rate, so
    the loop can actually converge; otherwise it is pinned."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    YIELD = {'minus1': -1.0, 'plus1': 1.0, 'plus5': 5.0}
    acts, t, sp = set(), t0, setpoint_kmh
    vt = v_ego_kmh * self.KPH
    slot, slot_acts, travel = None, set(), 0.0
    for i in range(n):
      t += self.STEP
      vt += vt_slope * self.STEP * self.KPH
      k = round(t / self.SZL_TICK)
      if slot is not None and k != slot and respond:
        for name in ('minus5', 'minus1', 'plus5', 'plus1'):
          if name in slot_acts:
            new = self._sim_minus5(sp) if name == 'minus5' else sp + YIELD[name]
            travel += abs(new - sp)
            sp = new
            break
        slot_acts = set()
      slot = k
      _, msgs = cc.update(make_stalk_carcontrol(accel, vt),
                          make_stalk_carstate(i % 15, v_ego=v_ego_kmh * self.KPH,
                                              setpoint=sp * self.KPH),
                          int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr == 404:
          got = {self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)}
          acts |= got
          slot_acts |= got
    return acts, t, sp, travel

  def test_narrow_band_cannot_open_an_episode(self):
    """An error of 2 km/h is inside SETPOINT_DEADZONE and outside
    SETPOINT_HOLD_DEADZONE. From cold that must send nothing — noise being
    unable to start a braking episode is the whole anti-flip property, and the
    hold band must not weaken it."""
    cc, mod = self._fresh_cc()
    assert mod.SETPOINT_HOLD_DEADZONE < mod.SETPOINT_DEADZONE
    # accel -0.25 -> bias -2.5 km/h -> sp_target 83.5; setpoint 85.5 -> err 2.0
    acts, _, _, _ = self._hold(cc, -0.25, 85.5, 0.0, 200)
    assert cc.setpoint_braking, "the latch should be on — this is a real decel"
    assert not cc.setpoint_commanding
    assert 'minus1' not in acts and 'minus5' not in acts, acts

  def test_a_started_episode_commands_into_the_narrow_band(self):
    """Same 2 km/h error, but with the episode already under way: now it
    commands. This is the mid-episode release — on route 459 the 3 km/h
    deadzone accounted for 51% of the times |a_ego| fell back under half of
    demand while the demand was still there."""
    cc, _ = self._fresh_cc()
    # Open the episode on a wide error, then step back into the narrow band.
    opened, t, _, _ = self._hold(cc, -0.25, 88.0, 0.0, 200)
    assert 'minus1' in opened and cc.setpoint_commanding, opened
    acts, _, _, _ = self._hold(cc, -0.25, 85.5, t, 200)
    assert 'minus1' in acts, "abandoned the episode inside the deadzone"

  def test_episode_end_clears_the_hold_band(self):
    """The narrow band belongs to one episode. When the braking latch releases,
    the next episode has to pay the full entry price again — otherwise a single
    episode would permanently widen the law's sensitivity to noise."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()

    v_ego = 86.0 * self.KPH
    t = 0.0
    # Falling vTarget with a real decel demand: latch engages and commands.
    vt = 86.0 * self.KPH
    for i in range(200):
      t += self.STEP
      vt -= 1.0 * self.STEP * self.KPH
      cc.update(make_stalk_carcontrol(-1.0, vt),
                make_stalk_carstate(i % 15, v_ego=v_ego, setpoint=90.0 * self.KPH),
                int(round(t * 1e9)))
    assert cc.setpoint_braking and cc.setpoint_commanding, "episode never opened"
    # Demand and plan both turn positive: the latch releases.
    for i in range(200):
      t += self.STEP
      vt += 1.0 * self.STEP * self.KPH
      cc.update(make_stalk_carcontrol(+1.0, vt),
                make_stalk_carstate(i % 15, v_ego=v_ego, setpoint=90.0 * self.KPH),
                int(round(t * 1e9)))
    assert not cc.setpoint_braking
    assert not cc.setpoint_commanding, "hold band survived the end of the episode"

  def test_restore_uses_the_same_deadzone_as_braking(self):
    """SETPOINT_DEADZONE opens a braking episode and gates every restore; only
    an episode under way uses the narrower SETPOINT_HOLD_DEADZONE. There is no
    separate restore threshold to drift out of step."""
    import bmw.carcontroller as mod
    assert not hasattr(mod, 'RESTORE_DEADZONE'), "restore threshold split off again"
    # 2 km/h low: inside the deadzone, leave it alone
    acts, _, _ = self._run(accel=0.0, v_ego_kmh=86.0, setpoint_kmh=84.0,
                           v_target_kmh=86.0, v_target_rate=0.0)
    assert 'plus1' not in acts, acts
    # Well past it: walk it back. Started far enough down that the settling
    # phase cannot finish the job before the measured phase begins.
    acts, _, _ = self._run(accel=0.0, v_ego_kmh=86.0, setpoint_kmh=72.0,
                           v_target_kmh=86.0, v_target_rate=0.0)
    assert 'plus1' in acts, acts

  def test_small_error_picks_minus1(self):
    """Just over the deadzone: a minus5 here could only overshoot, its yield
    being ten times minus1's with nowhere to put it."""
    # 87.5, not 87.0: the braking target keeps up to 0.2 km/h of DCC's hold
    # offset at this ask (change B), which pulled 87.0 just under the gate.
    acts, _, _ = self._run(accel=-0.25, v_ego_kmh=86.0, setpoint_kmh=87.5)
    assert 'minus1' in acts and 'minus5' not in acts, acts

  def test_bias_path_decel_uses_single(self):
    """Cadence does not set the step rate — yield is per burst — so SINGLE,
    which halves frames on the 0x194 counter-overwrite axis."""
    _, _, iv = self._run(accel=-0.6, v_ego_kmh=86.0, setpoint_kmh=88.0)
    assert iv > 35, f"expected SINGLE cadence, got {iv:.0f} ms"

  def test_large_demand_still_uses_minus1_when_little_is_owed(self):
    """The step follows the remaining error, not the demand: accel -1.5 with the
    setpoint already 10 km/h down has only a couple of km/h left to travel."""
    # v_target matches the setpoint through the settling phase, or the restore
    # branch lifts the setpoint back up and destroys the premise
    acts, _, _ = self._run(accel=-1.5, v_ego_kmh=86.0, setpoint_kmh=76.0,
                           v_target_kmh=76.0)
    assert 'minus5' not in acts, acts

  def test_concordance_blocks_a_cmd_noise_alone(self):
    """a_cmd dips negative but vTarget is flat: that is noise, not intent, so
    the bias must not be taken on. This is what made route 454 chatter — the
    setpoint changed direction 19.3 times a minute off a bare sign test on
    a_cmd, against the old law's 4.6, and delivered less decel for it."""
    acts, _, _ = self._run(accel=-0.6, v_ego_kmh=86.0, setpoint_kmh=86.0,
                           v_target_rate=0.0)
    assert 'minus1' not in acts and 'minus5' not in acts, acts

  def test_concordance_allows_a_real_decel(self):
    """Same demand, but vTarget is falling with it — both agree, so brake."""
    acts, _, _ = self._run(accel=-0.6, v_ego_kmh=86.0, setpoint_kmh=86.0)
    assert acts & {'minus1', 'minus5'}, acts

  def test_disagreement_holds_state_rather_than_releasing(self):
    """The rule is three-state: both negative brakes, both positive releases,
    disagreement holds. A vTarget that stops falling while a_cmd is still
    negative must not drop a gap that took seconds to build."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()
    t, szl = 0.0, 0
    v_ego = 86.0 * self.KPH
    vt = v_ego
    for phase, (a, rate) in enumerate([(-0.6, -0.6), (0.0, 0.0)]):
      for _ in range(120):
        t += self.STEP
        vt += rate * self.STEP
        if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
          szl = (szl + 1) % 15
        cc.update(make_stalk_carcontrol(a, vt),
                  make_stalk_carstate(szl, v_ego=v_ego, setpoint=86.0 * self.KPH),
                  int(round(t * 1e9)))
      if phase == 0:
        assert cc.setpoint_braking, "should have latched braking"
    # a_cmd 0.0 and no vTarget trend -> neither branch fires -> state held
    assert cc.setpoint_braking, "disagreement/neutral must hold, not release"

  def _drive(self, accel, v_ego_kmh, setpoint_kmh, seconds, respond=True,
             v_target_kmh=None, v_target_rate=None):
    """Explicit loop that exposes the controller, for the per-slot machinery.

    respond=False pins the setpoint, which is what a DCC that has stopped
    acting on us looks like.
    """
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()
    YIELD = {'minus1': -1.0, 'plus1': 1.0, 'plus5': 5.0}
    v_ego = v_ego_kmh * self.KPH
    vt0 = (v_target_kmh if v_target_kmh is not None else v_ego_kmh)
    sp_true = setpoint_kmh
    sp_obs = sp_true
    # DCC's first step lands ~0.13 s after a burst starts (measured), and the
    # 0x193 report is asynchronous to our slot. Applying the yield instantly at
    # the slot boundary would hide exactly the lag that makes pending necessary.
    STEP_LATENCY = 0.13
    t, szl, tobs = 0.0, 0, 0.09
    queued = []
    slot_acts, sent, max_pending, sp_min = set(), [], 0.0, sp_true
    for phase, (a, dur) in enumerate([(0.0, 1.0), (accel, seconds)]):
      el = 0.0
      for _ in range(int(round(dur / self.STEP))):
        t += self.STEP; el += self.STEP
        vt = (vt0 + (a if v_target_rate is None else v_target_rate) * el * 3.6) * self.KPH
        if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
          szl = (szl + 1) % 15
          if respond:
            for n in ('minus5', 'minus1', 'plus5', 'plus1'):
              if n in slot_acts:
                queued.append((t + STEP_LATENCY, n)); break
          slot_acts = set()
        while queued and queued[0][0] <= t:
          n = queued.pop(0)[1]
          # minus5 snaps to the grid, so the drop depends on where the setpoint
          # is when it lands, not on when it was queued.
          sp_true = max(0.0, self._sim_minus5(sp_true) if n == 'minus5'
                        else sp_true + YIELD[n])
        if t - tobs >= 0.20:
          tobs, sp_obs = t, sp_true
        _, msgs = cc.update(make_stalk_carcontrol(a, vt),
                            make_stalk_carstate(szl, v_ego=v_ego,
                                                setpoint=sp_obs * self.KPH),
                            int(round(t * 1e9)))
        for addr, dat, _bus in msgs:
          if addr == 404 and dat[2]:
            names = {self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)}
            slot_acts |= names
            if phase: sent.append((t, names))
        max_pending = max(max_pending, cc.setpoint_pending)
        sp_min = min(sp_min, sp_true)
    return cc, sent, max_pending, sp_true, sp_min

  def test_minus5_never_asserts_more_than_two_frames(self):
    """One press is all minus5 needs, and holding it longer makes DCC
    auto-repeat into a second grid step. Route 45c: 7 of 38 bursts took two
    steps, overshooting sp_target by a median 7.5 km/h — the setpoint reached
    the predicted grid point and kept going, before anything else we sent. No
    burst of 1-2 frames ever double-stepped; 4-frame bursts did so half the
    time.

    minus1 is unaffected and still holds its slot: it steps by 1 and has
    nowhere to run to.
    """
    _, sent, _, _, _ = self._drive(accel=-2.0, v_ego_kmh=86.0,
                                   setpoint_kmh=95.0, seconds=2.5)

    def runs(action):
      """Frame counts of each contiguous burst of `action`."""
      out, last = [], None
      for t, names in sent:
        if action not in names:
          continue
        if last is None or t - last > 0.12:
          out.append(1)
        else:
          out[-1] += 1
        last = t
      return out

    m5 = runs('minus5')
    assert m5, "expected minus5 to fire for this error"
    assert max(m5) <= 2, f"minus5 asserted for {max(m5)} frames; runs={m5}"
    # Whether a burst is 1 or 2 frames is the phase gate's call (frame 2 only
    # just before SZL's tick); TestMinus5PhaseGate pins that. Here: never more.
    m1 = runs('minus1')
    if m1:
      assert max(m1) >= 3, f"minus1 should still hold its slot; runs={m1}"

  def test_minus1_is_a_tap_never_a_hold(self):
    """DCC resets a deep setpoint to vEgo (a snap-up: braking drops ~0.5 m/s²
    for ~0.85 s) only out of a minus1 HOLD of >= ~0.4 s — 0 snaps in 248
    deep-gap steps from shorter runs vs 9-18% per step from longer ones
    (routes 515-52c). So minus1 asserts for at most MINUS1_MAX_SLOTS slot(s),
    then an idle slot releases the lever before the next tap.
    """
    import bmw.carcontroller as mod
    # -0.5 wants ~4 km/h: too little for minus5's grid landing, so this is
    # several minus1 slots in a row under the old law.
    _, sent, _, _, _ = self._drive(accel=-0.5, v_ego_kmh=86.0,
                                   setpoint_kmh=87.0, seconds=2.5)
    runs, start, last = [], None, None
    for t, names in sent:
      if 'minus1' not in names:
        continue
      if last is None or t - last > 0.12:
        if last is not None:
          runs.append((start, last))
        start = t
      last = t
    if last is not None:
      runs.append((start, last))
    assert len(runs) >= 2, f"expected repeated taps, got runs={runs}"
    slot = mod.CRUISE_STALK_IDLE_TICK_STOCK
    longest = max(b - a for a, b in runs)
    assert longest < mod.MINUS1_MAX_SLOTS * slot + 0.05, (
      f"minus1 asserted for {longest:.2f} s; runs={runs}")
    gaps = [runs[i + 1][0] - runs[i][1] for i in range(len(runs) - 1)]
    assert min(gaps) >= slot - 0.05, f"no idle slot between taps; gaps={gaps}"

  def test_accel_side_inverts_the_plant(self):
    """0.11.2's vTarget never implies more acceleration than aTarget, so it sits
    ~1 km/h ahead of the car — inside DCC's dead band (readback ~1.17 km/h above
    vEgo at zero accel; route 530: a 0.03-0.04 m/s² at a 0-2 km/h gap). The
    accel side therefore asks for the gap that delivers aTarget, like the decel
    side: v + accel / K_DCC_UP + DCC_HOLD_OFFSET_KMH."""
    import bmw.carcontroller as mod
    _, sent, _, sp_end, _ = self._drive(accel=0.3, v_ego_kmh=70.0, setpoint_kmh=71.0,
                                        seconds=3.0, v_target_kmh=71.0, v_target_rate=0.0)
    assert any('plus1' in n for _, n in sent), "the gap that delivers aTarget was not asked for"
    want = 70.0 + 0.3 / mod.K_DCC_UP + mod.DCC_HOLD_OFFSET_KMH
    # The accel side keeps no pending ledger, so steps in flight (0.13 s
    # latency, 5 Hz readback) overshoot by up to two whole steps at HOLD cadence
    # past the first integer at or above the target; on the car
    # vEgo closes that within ~1 s at the extra 0.2 m/s².
    assert want - 1.0 <= sp_end <= want + 2.5, f"setpoint {sp_end:.1f}, want ~{want:.1f}"
    # ...and it is the gap, not vTarget (71), that it settles near.
    assert sp_end >= 73.0, sp_end

  def test_accel_side_needs_the_planner_to_want_more_speed(self):
    """vTarget still guards the accel side: no plus while vTarget is not ahead
    of the car (v_error gate), whatever aTarget says."""
    # accel 0.6 wants a 6.8 km/h gap — past the restore deadzone, so this also
    # catches the restore branch chasing the gap around the v_error gate.
    acts, _, _ = self._run(accel=0.6, v_ego_kmh=70.0, setpoint_kmh=71.0,
                           v_target_kmh=70.0, v_target_rate=0.0)
    assert 'plus1' not in acts and 'plus5' not in acts, acts

  def test_braking_latches_when_v_target_sits_below_the_car(self):
    """Over the speed target vTarget is capped flat at v_cruise, so its trend
    never falls and the concordance gate never latched: route-518 bench held
    +2 km/h over vCruiseOut for 14 s with aTarget -0.5. A vTarget more than
    BRAKE_LATCH_BELOW_KMH under the car is the second estimate agreeing."""
    acts, _, _ = self._run(accel=-0.5, v_ego_kmh=72.0, setpoint_kmh=73.0,
                           v_target_kmh=70.0, v_target_rate=0.0)
    assert acts & {'minus1', 'minus5'}, acts

  def test_pending_prevents_a_second_minus5_before_the_first_is_seen(self):
    """The setpoint is only reported back at ~5 Hz. Without discounting what is
    already in flight, a large error draws minus5 in consecutive slots and
    overshoots by a whole grid step. The credit is now the REAL drop — the
    distance to the landing point — not an estimate, so the discount is exact.
    """
    import bmw.carcontroller as mod
    _, sent, max_pending, _, sp_min = self._drive(accel=-2.0, v_ego_kmh=86.0,
                                                  setpoint_kmh=95.0, seconds=1.5)
    assert any('minus5' in n for _, n in sent), "expected a minus5 for this error"
    floor = 86.0 - mod.SETPOINT_BIAS_MAX
    assert sp_min >= floor - mod.STEP5_GRID_KMH - 1.0, (
      f"setpoint reached {sp_min:.1f}, more than one grid step past {floor:.1f}")
    assert max_pending <= 2 * mod.STEP5_GRID_KMH + 1.0, (
      f"pending reached {max_pending:.1f}")

  def test_at_most_one_command_decision_per_slot(self):
    """Deciding every 10 ms cycle instead of once per SZL slot books a yield per
    cycle, so pending overtakes the error within a single slot and the law
    silences itself before DCC has done anything: 3 frames against 26."""
    _, sent, _, _, _ = self._drive(accel=-2.0, v_ego_kmh=86.0,
                                   setpoint_kmh=95.0, seconds=1.5)
    assert len(sent) >= 10, (
      f"only {len(sent)} frames — the law talked itself out of commanding")

  def test_commanding_resumes_if_the_setpoint_never_moves(self):
    """A DCC that stops acting on us never changes the reading, so pending would
    never clear and we would fall silent for good. PENDING_TIMEOUT is what
    bounds that."""
    _, sent, _, _, _ = self._drive(accel=-1.0, v_ego_kmh=86.0, setpoint_kmh=95.0,
                                   seconds=2.5, respond=False)
    late = [t for t, _ in sent if t > 2.0]
    assert late, "went silent for good against an unresponsive DCC"

  def test_partial_window_holds_rather_than_falling_back_to_accel(self):
    """Before DV_WINDOW of vTarget history exists there is no second estimate,
    so the gate holds state — it does not degrade to the bare accel sign test
    route 454 was driven on. The latch and the history are cleared together on
    disengage, so the state held is always not-braking."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()

    # Hard decel demand from the very first frame, with no history behind it.
    CS = make_stalk_carstate(0, v_ego=86.0 * self.KPH, setpoint=90.0 * self.KPH)
    CC = make_stalk_carcontrol(accel=-1.5, v_target=86.0 * self.KPH)
    n = cc.v_target_hist.maxlen
    for i in range(n - 1):
      cc.update(CC, CS, i * mod.DT_CTRL * 1e9)
      assert not cc.setpoint_braking, f"latched on a partial window at frame {i}"
    # One more frame fills it; vTarget has been flat, so still no agreement.
    cc.update(CC, CS, (n - 1) * mod.DT_CTRL * 1e9)
    assert not cc.setpoint_braking

  def test_dv_window_spans_several_model_frames(self):
    """modelV2 runs at 20 Hz, so 300 ms is 6 predictions — enough to average
    the plan's per-frame jitter without lagging real intent."""
    import bmw.carcontroller as mod
    assert mod.DV_WINDOW >= 0.25
    assert round(mod.DV_WINDOW * 20) >= 5

  def test_floor_still_blocks(self):
    """min_cruise_setpoint is minEnableSpeed + 1 = 31 km/h and the branch guard
    owns it: under half a step of headroom, and minus5 would land below it.
    (This once sat at 35 km/h with a flat vTarget and passed only because
    braking never latched.)"""
    acts, _, _ = self._run(accel=-1.0, v_ego_kmh=40.0, setpoint_kmh=31.5,
                           v_target_kmh=35.0, v_target_rate=0.0)
    assert 'minus1' not in acts and 'minus5' not in acts, acts

  def test_setpoint_at_the_dcc_minimum_is_not_cancelled(self):
    """openpilot never takes DCC to standby for low speed. Its own law stops
    3 km/h above DCC's minimum on the dash (31 raw = 33 shown, minimum 30), so
    a setpoint down at the minimum is the driver's, and DCC holds it. Only the
    driver disengages there, by braking or stalk cancel."""
    acts, _, _ = self._run(accel=0.0, v_ego_kmh=28.0, setpoint_kmh=28.0)
    assert 'cancel' not in acts, acts

  # ---- restore -----------------------------------------------------------

  def test_restores_with_plus1_when_demand_releases(self):
    """Setpoint parked 10 km/h low, demand gone: walk it back."""
    acts, _, iv = self._run(accel=0.0, setpoint_kmh=76.0)
    assert 'plus1' in acts, acts
    assert 'plus5' not in acts, "plus5 would park the setpoint high — a lurch"
    assert iv == pytest.approx(50.0, abs=6), iv

  def test_restore_stops_inside_the_deadzone(self):
    acts, _, _ = self._run(accel=0.0, setpoint_kmh=85.5)
    assert 'plus1' not in acts, acts

  def test_restore_runs_while_decel_demand_is_still_easing(self):
    """accel still negative but shallower than the parked bias — climb back."""
    acts, _, _ = self._run(accel=-0.2, setpoint_kmh=76.0)
    assert 'plus1' in acts, acts

  def test_never_pushes_setpoint_above_v_target(self):
    """Ceiling: at the set speed with no demand, nothing is sent."""
    acts, _, _ = self._run(accel=0.0, setpoint_kmh=86.0, v_target_kmh=86.0)
    assert 'plus1' not in acts and 'plus5' not in acts, acts

  # ---- the accel branch ---------------------------------------------------

  @pytest.mark.parametrize('accel', [0.2, 0.5])
  def test_accel_branch_uses_plus1(self, accel):
    acts, _, _ = self._run(accel=accel, v_target_kmh=92.0, setpoint_kmh=86.0)
    assert acts == {'plus1'}, acts

  def test_accel_cadence_follows_demand(self):
    """DCC reads accel magnitude from press rate: gentle demand goes out at
    SINGLE (50 ms), firm demand at HOLD."""
    _, _, slow = self._run(accel=0.15, v_target_kmh=92.0, setpoint_kmh=86.0)
    _, _, fast = self._run(accel=0.80, v_target_kmh=92.0, setpoint_kmh=86.0)
    assert slow > 35, f"gentle accel should use SINGLE cadence, got {slow:.0f} ms"
    assert fast < 35, f"firm accel should use HOLD cadence, got {fast:.0f} ms"

  def test_accel_side_never_sends_plus5(self):
    """plus5 snaps the setpoint up to the next multiple of 10 in one slot. The
    accel side climbs with plus1 only, whatever the demand and wherever the
    setpoint sits on that grid."""
    for setpoint in [86.0 + d for d in range(0, 10)]:
      acts, _, _ = self._run(accel=1.0, v_ego_kmh=86.0, setpoint_kmh=setpoint,
                             v_target_kmh=100.0)
      assert acts == {'plus1'}, (setpoint, acts)

  def test_accel_target_is_v_target_not_the_ask(self):
    """The accel side must chase the full v_target gap. Capping it at the
    instantaneous ask (tried in 3acdc35) starves acceleration: on route 45c the
    cap bound 88% of accel samples and cut the chasable gap from a median
    6.2 km/h to 0.9 — implied steady accel 0.57 -> 0.08 m/s². Braking, the gap
    IS the effort; accelerating, the setpoint is the destination, and the car
    cannot reach v_target unless the setpoint does.
    """
    # A small ask with a large speed gap: 0.1 m/s2 would cap the target at
    # vEgo + 1 km/h, which must NOT happen — v_target is 6 km/h up.
    acts, _, _ = self._run(accel=0.1, v_ego_kmh=86.0, setpoint_kmh=87.0,
                           v_target_kmh=92.0)
    assert 'plus1' in acts, ("capped at the ask instead of chasing v_target", acts)

  def test_real_accel_demand_is_untouched(self):
    """Above ~+0.3 m/s2 the ask exceeds v_target's own lead, so the min() keeps
    v_target as the ceiling and nothing about the accel branch changes. The cap
    can only ever bite where the demand is small."""
    for a in (0.4, 0.8):
      acts, _, _ = self._run(accel=a, v_ego_kmh=86.0, setpoint_kmh=86.0,
                             v_target_kmh=92.0)
      assert 'plus1' in acts, (a, acts)

  # ---- the safety invariant ----------------------------------------------

  @pytest.mark.parametrize('accel,setpoint_kmh', [
    (-0.5, 86.0), (-1.0, 86.0), (-2.5, 86.0), (0.0, 76.0), (-0.2, 76.0), (0.5, 86.0),
    (0.8, 86.0),
  ])
  def test_counter_always_steps_by_one(self, accel, setpoint_kmh):
    """The 5ECE/CD95 axis. Nothing here may emit a step other than +1."""
    _, steps, _ = self._run(accel=accel, setpoint_kmh=setpoint_kmh,
                            v_target_kmh=92.0 if accel > 0 else None)
    assert steps <= {1}, f"accel={accel} produced counter steps {steps}"

  def test_never_asks_shallower_than_the_old_law(self):
    """Monotonicity: sp_target is min'd against v_target, the old target, so
    the bias can only deepen the ask. v_target here is long_plan.vTarget — a
    ~0.5 s horizon plan speed close to vEgo, not the driver's set speed."""
    import bmw.carcontroller as mod
    for accel in (-0.05, -0.3, -0.8, -2.0):
      for v_ego, v_target in [(24.0, 24.0), (24.0, 23.0), (24.0, 25.0)]:
        bias = max(accel / mod.K_DCC, -mod.SETPOINT_BIAS_MAX) / 3.6
        assert min(v_target, v_ego + bias) <= v_target

  def test_decel_is_not_gated_on_v_error(self):
    """v_error inside the old deadzone with the setpoint above v_target: the
    pre-2026-09 gate blocked this on v_error, the setpoint law commands it."""
    acts, _, _ = self._run(accel=-0.5, v_ego_kmh=86.0, v_target_kmh=85.8,
                           setpoint_kmh=90.0)
    assert acts & {'minus1', 'minus5'}, acts


class TestSlotCommandNotResumedAfterRelease:
  """A slot's command that has been released on the wire is never resumed in
  that slot (routes 535 / 534). Route 535: minus5 frame 1 landed (52 -> 48),
  the error fell inside the hold deadzone, the trailing overwrite sent idle,
  and 90 ms later the gate reopened inside the SAME 200 ms slot. slot_cmd was
  still minus5 with one frame sent, so a "second frame" went out; DCC read it
  as a NEW press and took a second grid step.
  """

  KPH = 1 / 3.6
  STEP = 0.01
  T0 = 1.0
  ACTION = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _drive(self, accel_open, accel_closed, sp_start, sp_after, interrupt=True,
             until=0.6):
    """Steady 86 km/h, braking asked from T0. After the first transmitted
    decel frame the setpoint readback drops to sp_after and, if interrupt, the
    demand is eased so the gate closes; it is deepened again 60 ms after the
    first idle frame. Returns [(t, action name or None)] for every 0x194 frame
    after T0, plus the time of the first decel frame."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = _make_cc()
    v_ego = 86.0 * self.KPH
    t, szl, sp = 0.0, 0, sp_start
    accel_now = accel_open
    first_decel = first_idle = None
    frames = []
    while t < self.T0 + until:
      t += self.STEP
      if abs(t / 0.2 - round(t / 0.2)) < 1e-9:
        szl = (szl + 1) % 15
      a = 0.0 if t < self.T0 else accel_now
      # vTarget keeps ramping at the opening demand so the braking latch holds.
      vt = v_ego + (0.0 if t < self.T0 else accel_open * (t - self.T0))
      _, msgs = cc.update(make_stalk_carcontrol(a, vt),
                          make_stalk_carstate(szl, v_ego=v_ego, setpoint=sp * self.KPH),
                          int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr != 404 or t < self.T0:
          continue
        names = [self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)]
        name = names[0] if names else None
        frames.append((t, name))
        if name in ('minus1', 'minus5') and first_decel is None:
          first_decel = t
          sp = sp_after
          if interrupt:
            accel_now = accel_closed
        elif name is None and first_decel is not None and first_idle is None:
          first_idle = t
      if first_idle is not None and t >= first_idle + 0.06:
        accel_now = accel_open
    return frames, first_decel, first_idle

  def _check_not_resumed(self, name, **kw):
    frames, first_decel, first_idle = self._drive(**kw)
    assert first_decel is not None, frames
    assert first_idle is not None, "setup: no idle frame followed the first decel frame"
    slot = [n for t, n in frames if first_decel <= t < first_decel + 0.2 - 0.01]
    assert slot.count(name) == 1, (first_decel, first_idle, frames)

  def test_minus5_is_not_resumed_in_its_slot_after_an_idle_frame(self):
    self._check_not_resumed('minus5', accel_open=-1.2, accel_closed=-0.7,
                            sp_start=86.0, sp_after=78.0)

  def test_minus1_is_not_resumed_in_its_slot_after_an_idle_frame(self):
    self._check_not_resumed('minus1', accel_open=-0.5, accel_closed=-0.1,
                            sp_start=86.0, sp_after=85.0)

  def test_uninterrupted_minus5_is_released_after_its_frame_budget(self):
    frames, first_decel, _ = self._drive(accel_open=-1.2, accel_closed=-1.2,
                                         sp_start=86.0, sp_after=86.0,
                                         interrupt=False)
    names = [n for t, n in frames if t >= first_decel]
    # This phase is far from SZL's next tick, so the phase gate (change A)
    # releases after frame 1; the two-frame case is in TestMinus5PhaseGate.
    assert names[:1] == ['minus5'], frames
    assert names[1:2] != ['minus5'], frames

  def test_fresh_minus5_is_decided_in_the_next_slot(self):
    """The release only closes the slot it happened in: with the target still a
    grid step below, the following slot decides a new minus5."""
    frames, first_decel, first_idle = self._drive(
        accel_open=-1.2, accel_closed=-0.7, sp_start=86.0, sp_after=84.0,
        until=0.8)
    later = [n for t, n in frames if t >= first_decel + 0.2]
    assert 'minus5' in later, frames

  def test_command_delayed_behind_trailing_idle_is_still_sent(self):
    """Only a command that has had a frame on the wire can be released. After
    plus1 at HOLD cadence the trailing overwrite runs every 25 ms, so a decel
    decision's first frame waits for the lead window while idle frames go out.
    Those idle frames must not cancel it: braking would be starved for as long
    as the trailing overwrite runs."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = _make_cc()
    # sp 85.5, was 85.0: change B's hold offset (0.5 km/h at -0.17) pulled the
    # 85.0 error just under the 3 km/h gate; this test is about the idle frames.
    v_ego, sp = 83.0 * self.KPH, 85.5 * self.KPH
    t, szl = 0.0, 0
    flip = 0.92                      # mid-slot, one tick after a HOLD-cadence plus1
    frames = []
    while t < flip + 0.25:
      t += self.STEP
      if abs(t / 0.2 - round(t / 0.2)) < 1e-9:
        szl = (szl + 1) % 15
      a = 0.32 if t < flip else -0.17
      # vTarget above the car but falling, so the braking latch sets at the flip.
      _, msgs = cc.update(make_stalk_carcontrol(a, v_ego + (14.0 - 0.5 * t) * self.KPH),
                          make_stalk_carstate(szl, v_ego=v_ego, setpoint=sp),
                          int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr == 404:
          names = [self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)]
          frames.append((round(t, 2), names[0] if names else None))
    before = [n for t, n in frames if t < flip]
    after = [n for t, n in frames if t >= flip]
    assert before.count('plus1') >= 10, "setup: no HOLD-cadence plus1 burst before the flip"
    decel = [i for i, n in enumerate(after) if n in ('minus1', 'minus5')]
    assert decel, f"no decel frame within 250 ms of the braking demand: {after}"
    assert None in after[:decel[0]], f"setup: no idle frame preceded the decel frame: {after}"


class TestGasPedalRaisesSetpoint:
  """Driver on the gas while engaged: plus1 is sent continuously.

  Intended behaviour (original port, confirmed 2026-11-10): the driver speeds
  the car up to override openpilot's setpoint. The pedal takes the stalk
  channel from the setpoint law, whatever the planner is asking for, and the
  setpoint climbs for as long as the pedal is down.
  """

  SZL_TICK = 0.2
  STEP = 0.01
  KPH = 1 / 3.6
  ACTION = TestSetpointBias.ACTION

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _run(self, accel, v_target_kmh, gas=True, enabled=True, dur=1.0):
    """Hold one operating point at 86 km/h (setpoint 86) with the pedal down.
    Returns (action names sent, counter steps within bursts, longest gap
    between frames in s — None if fewer than two went out)."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = _make_cc()
    v_ego = setpoint = 86.0 * self.KPH
    t, szl, sent = 0.0, 0, []
    for _ in range(int(round(dur / self.STEP))):
      t += self.STEP
      if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
        szl = (szl + 1) % 15
      cs = make_stalk_carstate(szl, v_ego=v_ego, setpoint=setpoint)
      cs.out.gasPressed = gas
      _, msgs = cc.update(make_stalk_carcontrol(accel, v_target_kmh * self.KPH, enabled=enabled),
                          cs, int(round(t * 1e9)))
      sent += [(t, dat[1] & 0xF, dat[2]) for addr, dat, _bus in msgs if addr == 404]
    acts = {self.ACTION[b] for _, _, a2 in sent for b in self.ACTION if a2 & (1 << b)}
    gaps = [sent[i + 1][0] - sent[i][0] for i in range(len(sent) - 1)]
    return acts, _steps_within_bursts(sent), (max(gaps) if gaps else None)

  def test_gas_sends_plus1_where_the_law_is_silent(self):
    """Setpoint on target, no demand: nothing to send without the pedal."""
    acts, _, _ = self._run(accel=0.0, v_target_kmh=86.0, gas=False)
    assert acts == set()
    acts, steps, max_gap = self._run(accel=0.0, v_target_kmh=86.0)
    assert acts == {'plus1'}
    assert steps == {1}
    # One unbroken burst at SINGLE_INTERVAL (20 Hz), not a tap per slot.
    assert max_gap == pytest.approx(0.05, abs=0.011)

  def test_gas_overrides_a_braking_plan(self):
    """The pedal wins over the decel-side law: no minus commands go out."""
    acts, steps, _ = self._run(accel=-1.0, v_target_kmh=76.0)
    assert acts == {'plus1'}
    assert steps == {1}

  def test_gas_does_nothing_when_not_engaged(self):
    acts, _, _ = self._run(accel=0.0, v_target_kmh=86.0, enabled=False)
    assert 'plus1' not in acts


class TestSetpointDebtLedger:
  """Every downward bias is borrowed and has to be repaid.

  A setpoint left low keeps braking — the plant is symmetric — and the branches
  that restore it only run while openpilot is driving. So every exit that stops
  us commanding (openpilot disengaging, the driver braking) parks the bias in
  DCC's setpoint memory: the driver resumes expecting their set speed and gets
  one up to SETPOINT_BIAS_MAX low, braking into it. The ledger is what makes
  that recoverable.

  It is a ledger and not a "restore to vCruise" policy on purpose. While
  openpilot is disengaged, v_cruise does not track the driver's stalk presses
  (_update_v_cruise_non_pcm returns early when not enabled), so there is no
  live signal to reconcile against — the only safe rule is to repay exactly
  what we took, and to drop the claim entirely once the driver touches the
  stalk.

  On the car DCC only comes back through a stalk press, which drops the claim,
  so the repay branch is a fallback for DCC being on without openpilot and
  without a stalk press. Normally the restore branch raises the setpoint once
  openpilot re-engages. DESIGN.md: "The debt ledger".
  """

  SZL_TICK = 0.2
  STEP = 0.01
  KPH = 1 / 3.6
  @staticmethod
  def _sim_minus5(sp_kmh):
    """What DCC really does on minus5: snap down to the next multiple of 10
    strictly below, on the CLUSTER value. Exact on 54 of 54 measured landings.
    The harnesses model this rather than a fixed drop, because the drop is
    1-10 km/h depending only on where the setpoint already sits."""
    raw = round(sp_kmh + 2)
    return 10 * ((raw - 1) // 10) - 2

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  ACTION = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}

  def _cc(self):
    return _make_cc()

  def _phases(self, cc, phases):
    """phases: list of (seconds, dict of update kwargs). Returns actions seen
    per phase, so a repay can be told apart from the decel that caused it.

    Models the car, not a convenient abstraction, because the first version of
    this harness stepped the setpoint once per 200 ms and that was wrong in the
    way that hides overshoot. Measured on routes 452 + 453:

      - 0x193 reports the setpoint back at only ~5 Hz. That is the observation
        quantum, and it is what makes the loop blind for up to 200 ms — it is
        NOT a limit on how fast DCC moves the setpoint.
      - minus5/plus5 are accepted on ~67% of transmitted frames, 5 km/h each
        (modelled deterministically as two frames in every three).
      - minus1/plus1 are rate-limited by DCC's own auto-repeat, ~3.6 km/h/s
        sustained, however fast we transmit.

    So the harness keeps a true setpoint that moves at frame rate and an
    observed one that only refreshes at 5 Hz, and feeds the controller the
    observed one.

    The clock and the setpoint live on the controller, not this call:
    cruise_cmd throttles on now_nanos - last_cruise_tx_timestamp, so restarting
    time between calls makes dt_tx negative and silently drops every frame.
    """
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    t = getattr(cc, '_test_t', 0.0)
    szl = getattr(cc, '_test_szl', 0)
    out = []
    STEP1_PERIOD = 0.22          # s between steps -> ~4.5 km/h/s, measured
    OBS_PERIOD = 0.2             # s — 0x193 report rate
    for dur, kw in phases:
      if not hasattr(cc, '_sim_true'):
        cc._sim_true = kw.get('setpoint_kmh', 86.0)
        cc._sim_setpoint = cc._sim_true
        cc._sim_vcruise = kw.get('v_cruise_kmh', cc._sim_true)
        cc._sim_f5 = 0
        cc._sim_t1 = -9.0
        cc._sim_obs = 0.0
        cc._sim_min_true = cc._sim_true
      acts = set()
      ph_elapsed = 0.0
      for _ in range(int(round(dur / self.STEP))):
        t += self.STEP
        ph_elapsed += self.STEP
        if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
          szl = (szl + 1) % 15
        if t - cc._sim_obs >= OBS_PERIOD:          # 5 Hz observation
          cc._sim_obs = t
          cc._sim_setpoint = cc._sim_true
        cs = make_stalk_carstate(szl,
                                 v_ego=kw.get('v_ego_kmh', 86.0) * self.KPH,
                                 setpoint=cc._sim_setpoint * self.KPH,
                                 human_pressing=kw.get('human', False),
                                 dcc_enabled=kw.get('dcc', True),
                                 available=kw.get('available', True),
                                 v_cruise=cc._sim_vcruise)
        ccx = make_stalk_carcontrol(kw.get('accel', 0.0),
                                    (kw.get('v_target_kmh', 86.0) * self.KPH
                                     + kw.get('accel', 0.0) * ph_elapsed),
                                    enabled=kw.get('enabled', True))
        _, msgs = cc.update(ccx, cs, int(round(t * 1e9)))
        for addr, dat, _bus in msgs:
          if addr != 404:
            continue
          seen = {self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)}
          acts |= seen
          # yield is per burst, not per frame: one step's worth per SZL slot
          if t - cc._sim_t1 >= STEP1_PERIOD:
            cc._sim_t1 = t
            if 'minus5' in seen: cc._sim_true -= 10.0
            elif 'minus1' in seen: cc._sim_true -= 1.0
            elif 'plus5' in seen: cc._sim_true += 5.0
            elif 'plus1' in seen: cc._sim_true += 1.0
          cc._sim_true = max(0.0, cc._sim_true)
          cc._sim_min_true = min(cc._sim_min_true, cc._sim_true)
      out.append(acts)
    cc._test_t, cc._test_szl = t, szl
    return out

  def test_debt_accrues_on_decel(self):
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (1.5, {'accel': -0.8})])
    assert cc.setpoint_debt > 0

  def test_debt_is_capped(self):
    cc, mod = self._cc()
    self._phases(cc, [(1.0, {}), (8.0, {'accel': -3.0})])
    assert cc.setpoint_debt <= mod.SETPOINT_BIAS_MAX

  def test_debt_repaid_by_restore_branch(self):
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (1.5, {'accel': -0.8})])
    owed = cc.setpoint_debt
    assert owed > 0
    self._phases(cc, [(3.0, {'accel': 0.0, 'setpoint_kmh': 76.0})])
    assert cc.setpoint_debt < owed

  def test_pending_cancel_outranks_the_repay(self):
    """An openpilot disengage raises cruise_cancel, and that must win: the
    repay is never allowed to hold the bus while a cancel is outstanding.

    Disengaging always cancels first, so DCC goes to standby before any repay
    (see test_debt_survives_dcc_standby)."""
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (1.5, {'accel': -0.8})])
    assert cc.setpoint_debt > 0
    acts, = self._phases(cc, [(2.0, {'enabled': False, 'setpoint_kmh': 76.0})])
    assert acts == {'cancel'}, acts

  def test_repay_never_uses_plus5(self):
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (2.0, {'accel': -2.5}),
                      (1.0, {'enabled': False, 'dcc': False})])
    acts, = self._phases(cc, [(2.0, {'enabled': False, 'setpoint_kmh': 74.0})])
    assert 'plus1' in acts, acts
    assert 'plus5' not in acts, "plus5 repay parks the setpoint high — a lurch"

  def test_driver_on_the_stalk_cancels_the_claim(self):
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (1.5, {'accel': -0.8})])
    assert cc.setpoint_debt > 0
    self._phases(cc, [(0.3, {'enabled': False, 'human': True, 'setpoint_kmh': 76.0})])
    assert cc.setpoint_debt == 0.0
    acts, = self._phases(cc, [(1.0, {'enabled': False, 'setpoint_kmh': 76.0})])
    assert 'plus1' not in acts, acts

  def test_losing_dcc_availability_clears_the_claim(self):
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (1.5, {'accel': -0.8})])
    assert cc.setpoint_debt > 0
    self._phases(cc, [(0.3, {'enabled': False, 'available': False})])
    assert cc.setpoint_debt == 0.0

  def test_debt_survives_dcc_standby(self):
    """Standby alone keeps the setpoint memory and the debt, so the fallback
    repay runs if DCC is on again without a stalk press. (On the car it takes a
    stalk press, which drops the claim: test_driver_on_the_stalk_cancels_the_claim.)"""
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (1.5, {'accel': -0.8})])
    owed = cc.setpoint_debt
    self._phases(cc, [(1.0, {'enabled': False, 'dcc': False})])
    assert cc.setpoint_debt == owed
    acts, = self._phases(cc, [(2.0, {'enabled': False, 'setpoint_kmh': 76.0})])
    assert 'plus1' in acts, acts
    assert cc.setpoint_debt < owed

  def test_no_repay_below_the_deadzone(self):
    cc, _ = self._cc()
    acts, = self._phases(cc, [(2.0, {'enabled': False, 'setpoint_kmh': 86.0})])
    assert 'plus1' not in acts, acts

  def test_counter_steps_by_one_through_a_repay(self):
    """The 5ECE/CD95 axis, on the one path that transmits with openpilot out."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (2.0, {'accel': -2.5}),
                      (1.0, {'enabled': False, 'dcc': False})])
    t, szl, sent = cc._test_t, cc._test_szl, []
    for _ in range(300):
      t += self.STEP
      if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
        szl = (szl + 1) % 15
      _, msgs = cc.update(
        make_stalk_carcontrol(0.0, 86.0 * self.KPH, enabled=False),
        make_stalk_carstate(szl, v_ego=86.0 * self.KPH, setpoint=74.0 * self.KPH),
        int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr == 404:
          sent.append(dat[1] & 0xF)
    assert len(sent) > 4, sent
    steps = {(sent[i + 1] - sent[i]) % 15 for i in range(len(sent) - 1)}
    assert steps <= {1}, steps

  def test_debt_tracks_real_setpoint_movement_not_frames(self):
    """Regression. The first ledger counted transmitted frames, so it hit the
    SETPOINT_BIAS_MAX cap after 4 frames (60 ms) while DCC had moved the
    setpoint by at most one step. Debt must equal what the setpoint actually
    lost, and must not be pinned to the cap on the way there."""
    cc, mod = self._cc()
    self._phases(cc, [(1.0, {}), (0.5, {'accel': -0.8})])
    assert cc.setpoint_debt < mod.SETPOINT_BIAS_MAX, "pinned to the cap again"
    # against the OBSERVED setpoint, not the true one: debt is read off 0x193
    # at ~5 Hz, so it lags the real setpoint by up to one report period. That
    # lag is the thing the blind-window bound exists to keep small.
    assert cc.setpoint_debt == pytest.approx(cc._sim_vcruise - cc._sim_setpoint, abs=1e-6)
    assert cc._sim_setpoint - cc._sim_true <= 2.0, "observation lagging by more than 2 steps"

  def test_repay_continues_until_the_setpoint_really_returns(self):
    """The other half of that bug: decrementing per frame let the repay call
    itself settled after ~0.6 s having actually returned about 3 km/h. The
    setpoint has to come all the way back."""
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (4.0, {'accel': -1.2}),
                      (1.0, {'enabled': False, 'dcc': False})])
    borrowed = cc._sim_vcruise - cc._sim_true
    assert borrowed > 4, borrowed
    self._phases(cc, [(8.0, {'enabled': False})])
    assert cc._sim_vcruise - cc._sim_true < 1.0, (
      f"setpoint still {cc._sim_vcruise - cc._sim_true:.1f} km/h low")
    assert cc.setpoint_debt < 1.0

  def test_repay_stops_at_the_handback_point(self):
    """It must not run the setpoint past the driver's set speed."""
    cc, _ = self._cc()
    self._phases(cc, [(1.0, {}), (4.0, {'accel': -1.2}),
                      (1.0, {'enabled': False, 'dcc': False}),
                      (12.0, {'enabled': False})])
    assert cc._sim_true <= cc._sim_vcruise + 1e-6, (cc._sim_true, cc._sim_vcruise)

  def test_blind_window_overshoot_is_bounded(self):
    """The hazard the 5 Hz observation rate creates. We command blind for up to
    200 ms, so whatever the command commits in that window lands before any of
    it is visible. minus5 at HOLD cadence committed ~27 km/h — 2.6 m/s² of
    braking nobody asked for — so it is released after one or two frames and its
    landing is checked against the target. minus1 commits about 1 km/h over the
    same window, so the bound here is tight.
    SETPOINT_BIAS_MAX does not help with this: it caps the target, not the
    overshoot past it.

    Hold a demand that pins the bias to the cap and check the setpoint never
    runs far past where the law asked it to go."""
    cc, mod = self._cc()
    v_ego = 86.0
    # accel and duration chosen so v_target stays above vEgo - SETPOINT_BIAS_MAX
    # for the whole phase: the cap has to be what governs the floor, not the
    # ramping v_target, or this measures the harness rather than the law.
    self._phases(cc, [(1.0, {}), (2.5, {'accel': -1.2, 'v_ego_kmh': v_ego})])
    floor = v_ego - mod.SETPOINT_BIAS_MAX
    overshoot = floor - cc._sim_min_true
    assert overshoot <= 2.0, (
      f"setpoint reached {cc._sim_min_true:.1f}, {overshoot:.1f} km/h past the "
      f"{floor:.1f} floor = {overshoot * 0.0935:.2f} m/s2 of unasked-for braking")


class TestLateralTiming:
  """steerActuatorDelay is the only input to lagd's initial_lag, which this car
  has not moved off so far (lagd has not converged): lateralDelay = SAD + 0.2. Routes
  4d4/4d5 measured target -> yaw 0.90-1.0 s on straights, but that is mostly
  rack stiction on small corrections, not a pure delay: SAD 0.7 (route 4d9)
  made the model's own corrections overshoot - sway-band oscillation ~2x with
  no add-ons, "hardly driveable". Back to 0.4 (lat_action_t 0.65 s)."""

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mods in (make_carcontroller_mocks(), make_cereal_mocks()):
      for name, mod in mods.items():
        monkeypatch.setitem(sys.modules, name, mod)

    class Base:
      def __init__(self, *a, **kw): pass
      @staticmethod
      def configure_torque_tune(*a, **kw): pass
    monkeypatch.setattr(sys.modules['opendbc.car.interfaces'], 'CarInterfaceBase', Base)

  def test_steer_actuator_delay_is_the_field_proven_value(self):
    from types import SimpleNamespace
    import bmw.interface as mod
    importlib.reload(mod)
    ret = SimpleNamespace(flags=0, wheelbase=2.76, lateralTuning=None)
    mod.CarInterface._get_params(ret, 'BMW_E90', {1: {0x22F: 8}}, [], False, False, False)
    assert ret.steerActuatorDelay == pytest.approx(0.4)


class TestSafetyParam:
  """safetyParam tells the panda whether the Ocelot servo is fitted. With
  BMW_PARAM_STEPPER_SERVO the firmware RX-checks the servo status (0x22F) and
  allows steering commands (0x22E); without it, neither — so a car with no
  servo can still engage longitudinal-only instead of raising controlsMismatch
  (route 4a7, servo unplugged)."""

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mods in (make_carcontroller_mocks(), make_cereal_mocks()):
      for name, mod in mods.items():
        monkeypatch.setitem(sys.modules, name, mod)

    class Base:
      def __init__(self, *a, **kw): pass
      @staticmethod
      def configure_torque_tune(*a, **kw): pass
    monkeypatch.setattr(sys.modules['opendbc.car.interfaces'], 'CarInterfaceBase', Base)

  def _safety_param(self, fingerprint):
    from types import SimpleNamespace
    import bmw.interface as mod
    importlib.reload(mod)
    ret = SimpleNamespace(flags=0, wheelbase=2.76, lateralTuning=None)
    mod.CarInterface._get_params(ret, 'BMW_E90', fingerprint, [], False, False, False)
    return ret.safetyConfigs[0].safetyParam

  def test_servo_on_f_can_sets_the_bit(self):
    from bmw.values import BmwSafetyFlags
    assert self._safety_param({1: {0x22F: 8}}) == BmwSafetyFlags.STEPPER_SERVO

  def test_servo_on_aux_can_sets_the_bit(self):
    from bmw.values import BmwSafetyFlags
    assert self._safety_param({2: {0x22F: 8}}) == BmwSafetyFlags.STEPPER_SERVO

  def test_no_servo_leaves_it_clear(self):
    assert self._safety_param({0: {0x1A0: 8}, 1: {0x0C9: 8}}) == 0

  def test_flag_matches_the_firmware_define(self):
    import re
    from bmw.values import BmwSafetyFlags
    src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'safety', 'bmw.h')).read()
    m = re.search(r'#define BMW_PARAM_STEPPER_SERVO (\d+)U', src)
    assert m and int(m.group(1)) == BmwSafetyFlags.STEPPER_SERVO



class TestTempsPayload:
  """bmw_temps plugin-bus payload: engine temps, plus the servo's own board
  temperature when a servo is fitted (2026-10-17, for drive-to-drive debug)."""

  @pytest.fixture(autouse=True)
  def _cereal(self, monkeypatch):
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _cp(self, d):
    from types import SimpleNamespace
    return SimpleNamespace(vl=d)

  def test_engine_and_servo_temps(self):
    from bmw.carstate import temps_payload
    pt = self._cp({'EngineData': {'TEMP_ENG': 88.4, 'TEMP_EOI': 95.6}})
    aux = self._cp({'STEERING_STATUS': {'TEMPERATURE': 31.0}})
    assert temps_payload(pt, aux, servo=True) == {'coolant': 88, 'oil': 96, 'servo': 31}

  def test_no_servo_no_servo_temp(self):
    from bmw.carstate import temps_payload
    pt = self._cp({'EngineData': {'TEMP_ENG': 88.4, 'TEMP_EOI': 95.6}})
    assert temps_payload(pt, None, servo=False) == {'coolant': 88, 'oil': 96}


# ============================================================
# steer_angle_offset subscription
# ============================================================

class TestSteerAngleOffsetSub:
  """carstate follows a steer_angle_offset publisher when its plugin-bus socket
  exists. The socket is looked for once a second; the subscription is drained
  every frame."""

  @pytest.fixture
  def rig(self, monkeypatch, tmp_path):
    from types import ModuleType, SimpleNamespace
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    import bmw.carstate as cs_mod

    class FakeSub:
      made = []
      def __init__(self, topics):
        self.topics, self.queue, self.closed = topics, [], False
        FakeSub.made.append(self)
      def drain(self, topic):
        return (topic, self.queue.pop(0)) if self.queue else None
      def close(self):
        self.closed = True

    bus = ModuleType('openpilot.selfdrive.plugins.plugin_bus')
    bus.PluginSub = FakeSub
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.plugins.plugin_bus', bus)

    probes = []
    real_os = cs_mod.os

    class _Path:
      def exists(self, p):
        probes.append(p)
        return real_os.path.exists(p)
      def __getattr__(self, name):
        return getattr(real_os.path, name)

    class _Os:
      path = _Path()
      def __getattr__(self, name):
        return getattr(real_os, name)

    monkeypatch.setattr(cs_mod, 'os', _Os())
    sock = tmp_path / 'steer_angle_offset'
    monkeypatch.setattr(cs_mod, 'STEER_OFFSET_SOCKET', str(sock), raising=False)
    listener = cs_mod.SteerOffsetListener()
    step = lambda n=1: [listener.poll() for _ in range(n)]
    return SimpleNamespace(listener=listener, step=step, sock=sock, probes=probes, subs=FakeSub.made)

  def test_socket_is_probed_once_a_second_not_every_frame(self, rig):
    rig.step(300)
    assert len(rig.probes) == 3, len(rig.probes)
    assert set(rig.probes) == {str(rig.sock)}

  def test_publisher_is_subscribed_and_drained_every_frame(self, rig):
    rig.sock.touch()
    assert rig.step() == [None]
    assert len(rig.subs) == 1 and rig.subs[0].topics == ['steer_angle_offset']
    rig.subs[0].queue.append({'offset': 1.5})
    assert rig.step(2) == [1.5, None]

  def test_publisher_appearing_later_is_found_within_a_second(self, rig):
    rig.step(50)
    assert not rig.subs
    rig.sock.touch()
    rig.step(100)
    assert len(rig.subs) == 1

  def test_vanished_publisher_is_dropped_within_a_second(self, rig):
    rig.sock.touch()
    rig.step()
    rig.sock.unlink()
    rig.step(100)
    assert rig.subs[0].closed
    rig.sock.touch()
    rig.step(100)
    assert len(rig.subs) == 2, "a returning publisher gets a fresh subscription"


# ============================================================
# CAN parser message declarations (route 501, 2026-10-25)
# ============================================================

class TestCanParserDeclarations:
  """The opendbc CANParser learns a lazily added (vl[]) message's rate ONCE, from
  the first >= 3 frames spanning > 1 s, and times it out at ten periods of that
  guess for the rest of the drive. Status_contact_handbrake (0x34F) is a 0.2 Hz
  heartbeat plus a frame per handbrake change: three change frames at ignition
  taught the parser 3.2 Hz, every 5 s heartbeat gap then timed out, canValid
  was false 38 % of route 501 and selfdrived raised canError ("Unknown Vehicle
  Variant": no-entry + immediate disable). Slow or event-driven PT-CAN messages
  must be declared with their nominal rate (or nan), never left to vl[]."""

  @pytest.fixture(autouse=True)
  def _cereal(self, monkeypatch):
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _pt_messages(self, monkeypatch):
    from types import SimpleNamespace
    # The opendbc stub's CarStateBase is a MagicMock instance; subclassing it
    # turns CarState into a Mock and loses the staticmethod. Give the stub a
    # real base class and reload carstate so CarState is a real class here.
    monkeypatch.setattr(sys.modules['opendbc.car.interfaces'], 'CarStateBase', type('CarStateBase', (), {}), raising=False)
    import bmw.carstate as cs
    importlib.reload(cs)
    calls = []

    class Recorder:
      def __init__(self, dbc, messages, bus):
        calls.append((dbc, list(messages), bus))

    monkeypatch.setattr(cs, 'CANParser', Recorder)
    monkeypatch.setattr(cs, 'DBC', {'BMW_E90': {cs.Bus.pt: 'pt.dbc', cs.Bus.body: 'fcan.dbc', cs.Bus.alt: 'servo.dbc'}})
    cs.CarState.get_can_parsers(SimpleNamespace(carFingerprint='BMW_E90'))
    pt = [c for c in calls if c[0] == 'pt.dbc']
    assert len(pt) == 1
    return dict(pt[0][1])

  def test_slow_event_driven_messages_declared_with_nominal_rate(self, monkeypatch):
    import math
    pt = self._pt_messages(monkeypatch)
    # 5 s heartbeat + change events: declared 0.2 Hz -> 50 s timeout, never learned from a change burst
    assert pt['Status_contact_handbrake'] == pytest.approx(0.2)
    # 1 Hz idle + bursts while a button is held: declared 1 Hz -> 10 s timeout
    assert pt['SteeringButtons'] == 1
    # no declared rate may be 0: 0 means "learn it", the failure mode above
    for name, freq in pt.items():
      assert math.isnan(freq) or freq > 0, name

  def test_terminal_status_subscribed_without_timeout(self, monkeypatch):
    # 0x130 TerminalStatus (CAS): ignition / terminal state, 10 Hz on PT-CAN (route 5c9).
    # Subscribed for future BMW platforms with no timeout (user): it never affects canValid.
    # The KL15 wire stays the panda's ignition source.
    import math
    pt = self._pt_messages(monkeypatch)
    assert math.isnan(pt['TerminalStatus'])

  def test_cruise_messages_keep_no_timeout(self, monkeypatch):
    import math
    pt = self._pt_messages(monkeypatch)
    for name in ('TurnSignals', 'DynamicCruiseControlStatus', 'CruiseControlStatus', 'CruiseControlStalk'):
      assert math.isnan(pt[name]), name


# ============================================================
# Driver-spin hold (servo torque path)
# ============================================================

def _make_servo_cc(monkeypatch):
  """A servo + DCC CarController, steer frames recorded instead of packed
  (the stalk packer stub only knows 0x194). Returns (controller, module, sent)."""
  import bmw.carcontroller as mod
  importlib.reload(mod)
  from bmw.values import BmwFlags
  CP = MagicMock()
  CP.flags = BmwFlags.STEPPER_SERVO_CAN | BmwFlags.DYNAMIC_CRUISE_CONTROL
  CP.minEnableSpeed = 30 / 3.6
  sent = []
  monkeypatch.setattr(mod.bmwcan, 'create_steer_command',
                      lambda frame, mode, steer_tq=0, steer_delta=0: sent.append((mode, steer_tq)) or ('steer', mode, steer_tq))
  return mod.CarController({0: 'bmw_e9x_e8x'}, CP), mod, sent


class TestSpinHold:
  """Route 4f8 s0 t 47 s: the driver unwound a right turn at 160 deg/s (column)
  while the controller ramped 0.75 -> 2.6 Nm the same way. Above its no-load
  speed the servo reported 0..1 Nm, the panda's TorqueMotorLimited check
  rejected 17 frames (one rejection zeroes its rate base, so the cascade only
  ends when the command falls below 0.25 Nm), the servo soft-offed after 50 ms
  and steerFaultTemporary followed. The hold keeps the command at or below the
  servo's reported torque while the wheel spins along it faster than
  SPIN_HOLD_ON_DPS, so the panda never sees an error above 1 Nm.

  Replay over routes 4f1-4ff (2.8 h engaged): 150/100 fires 147 frames, turns
  the 4f8 burst's 27 model violations into 0; 180/120 misses it; 120/80 fires
  three times as often for nothing more.
  """

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _setup(self, monkeypatch, last_nm):
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod, sent = _make_servo_cc(monkeypatch)
    cc.apply_torque_last = last_nm
    cs = make_stalk_carstate(szl_counter=0)
    cs.out.steeringRateDeg = 0.0
    cs.out.steeringPressed = False
    ctrl = make_stalk_carcontrol(accel=0.0, v_target=24.0)
    ctrl.latActive = True
    self._t = 0
    return cc, mod, sent, cs, ctrl

  def _step(self, cc, mod, cs, ctrl, demand_nm, rate_dps, reported_nm):
    cs.out.steeringRateDeg = rate_dps
    cs.out.steeringTorqueEps = reported_nm
    ctrl.actuators.torque = demand_nm / mod.CarControllerParams.STEER_MAX
    self._t += 10_000_000
    out, _ = cc.update(ctrl, cs, self._t)
    return out.torqueOutputCan

  def test_threshold_sits_above_the_servo_no_load_speed(self, monkeypatch):
    # ~210 deg/s at the actuator through the 17:25 printed gears = ~143 deg/s at
    # the column: a faster wheel can only be the driver (or the road), never us.
    _, mod, _, _, _ = self._setup(monkeypatch, 0.0)
    assert mod.SPIN_HOLD_ON_DPS > 210 * 17 / 25
    assert mod.SPIN_HOLD_OFF_DPS < mod.SPIN_HOLD_ON_DPS

  def test_holds_at_the_reported_torque(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch, 1.9)
    out = self._step(cc, mod, cs, ctrl, demand_nm=2.5, rate_dps=+160, reported_nm=0.5)
    assert out == pytest.approx(0.5)
    assert sent[-1] == (mod.SteeringModes.TorqueControl, pytest.approx(0.5))
    assert cc.spin_hold and cc.spin_hold_frames == 1

  def test_drop_is_instant(self, monkeypatch):
    # The panda allows any decrease; waiting for STEER_DELTA_DOWN would leave
    # the command 1 Nm above a collapsed report for ten frames — the cascade.
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 2.0)
    assert self._step(cc, mod, cs, ctrl, 2.5, +160, 0.0) == pytest.approx(0.0)

  def test_only_along_the_command(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.9)
    # wheel spinning against the command: the servo is braking it, torque is real
    # (reported at the command: a report 1 Nm below it is the servo ceiling's case)
    assert self._step(cc, mod, cs, ctrl, 2.5, -160, 1.9) == pytest.approx(2.0)
    assert not cc.spin_hold

  def test_below_threshold_is_the_normal_limiter(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.9)
    assert self._step(cc, mod, cs, ctrl, 2.5, +140, 1.9) == pytest.approx(2.0)

  def test_hysteresis_and_release_ramp(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.9)
    assert self._step(cc, mod, cs, ctrl, 2.5, +160, 0.5) == pytest.approx(0.5)   # enters above ON
    assert self._step(cc, mod, cs, ctrl, 2.5, +120, 0.5) == pytest.approx(0.5)   # stays between OFF and ON
    assert self._step(cc, mod, cs, ctrl, 2.5, +90, 0.5) == pytest.approx(0.6)    # releases below OFF, ramps up
    assert self._step(cc, mod, cs, ctrl, 2.5, 0, 0.5) == pytest.approx(0.7)      # STEER_DELTA_UP per frame, no jump
    assert cc.spin_hold_frames == 2

  def test_never_raises_the_command(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.9)
    assert self._step(cc, mod, cs, ctrl, 2.5, +160, 3.0) == pytest.approx(2.0)
    assert cc.spin_hold   # gated on, but a report above the command changes nothing

  def test_opposite_sign_report_holds_at_zero(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.9)
    assert self._step(cc, mod, cs, ctrl, 2.5, +160, -0.5) == pytest.approx(0.0)

  def test_negative_direction_mirrors(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, -1.9)
    assert self._step(cc, mod, cs, ctrl, -2.5, -160, -0.5) == pytest.approx(-0.5)
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, -1.9)
    assert self._step(cc, mod, cs, ctrl, -2.5, +160, -1.9) == pytest.approx(-2.0)

  def test_steering_pressed_is_not_required(self, monkeypatch):
    # steeringPressed here is the voice button or the gas pedal, not a hand on
    # the wheel; the 4f8 episode only had it set because the driver was on the
    # gas. A coasting turn exit must be caught too.
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.9)
    cs.out.steeringPressed = False
    cs.out.gasPressed = False
    assert self._step(cc, mod, cs, ctrl, 2.5, +160, 0.5) == pytest.approx(0.5)

  def test_state_clears_when_lateral_is_off(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.9)
    self._step(cc, mod, cs, ctrl, 2.5, +160, 0.5)
    assert cc.spin_hold
    ctrl.latActive = False
    self._step(cc, mod, cs, ctrl, 2.5, +160, 0.5)
    assert not cc.spin_hold


class TestServoTorqueCeiling:
  """Route 511 seg 1 (~22 km/h, tight turn, wheel -100..-143 deg): the command
  ramped to 9.6 Nm while the servo saturated at 8.4-8.8 Nm (its real maximum:
  no report on 4f7-511 exceeds 8.8). The panda's TorqueMotorLimited check
  allows at most max(reported over its last 6 samples, 0) + 1 Nm, rejected 7
  frames, the servo soft-offed, the re-arm reset it to 0 and the wheel sprang
  back ~16 deg; twice, 1 s apart. The ceiling mirrors that check one step
  inside it: the report window is one sample shorter than the panda's, so it
  lies inside whichever window the panda holds, and the margin is one wire
  quantum (0.125 Nm) under its 1 Nm. Replay over 4f7-511 (113 min engaged): it
  binds only at those two bursts and at the pre-spin-hold 4f7 soft-offs.
  """

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _setup(self, monkeypatch, last_nm, history=()):
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod, sent = _make_servo_cc(monkeypatch)
    cc.apply_torque_last = last_nm
    cc.servo_reports.extend(history)
    cs = make_stalk_carstate(szl_counter=0)
    cs.out.steeringRateDeg = 0.0
    cs.out.steeringPressed = False
    ctrl = make_stalk_carcontrol(accel=0.0, v_target=24.0)
    ctrl.latActive = True
    self._t = 0
    return cc, mod, sent, cs, ctrl

  def _step(self, cc, mod, cs, ctrl, demand_nm, reported_nm):
    cs.out.steeringTorqueEps = reported_nm
    ctrl.actuators.torque = demand_nm / mod.CarControllerParams.STEER_MAX
    self._t += 10_000_000
    out, _ = cc.update(ctrl, cs, self._t)
    return out.torqueOutputCan

  def test_stays_inside_the_panda_check(self, monkeypatch):
    _, mod, _, _, _ = self._setup(monkeypatch, 0.0)
    assert mod.SERVO_CEILING_MARGIN_NM == pytest.approx(1.0 - 0.125)   # bmw.h max_torque_error 1 Nm
    assert mod.SERVO_CEILING_SAMPLES == 6 - 1                          # MAX_SAMPLE_VALS 6

  def test_saturated_servo_caps_the_command(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch, 9.3, [8.4] * 4)
    out = self._step(cc, mod, cs, ctrl, demand_nm=9.6, reported_nm=8.4)
    assert out == pytest.approx(8.4 + 0.875)
    assert sent[-1] == (mod.SteeringModes.TorqueControl, pytest.approx(9.275))
    assert cc.apply_torque_last == pytest.approx(9.275)       # the rate base is what was sent

  def test_a_one_frame_dip_is_bridged_by_the_window(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 9.4, [8.4, 8.6, 8.4, 8.5])
    assert self._step(cc, mod, cs, ctrl, 9.6, 6.4) == pytest.approx(8.6 + 0.875)

  def test_window_is_five_reports(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 9.0, [9.0, 8.0, 8.0, 8.0])
    assert self._step(cc, mod, cs, ctrl, 9.6, 8.0) == pytest.approx(9.1)    # 9.0 still in the window: 9.875
    assert self._step(cc, mod, cs, ctrl, 9.6, 8.0) == pytest.approx(8.875)  # 9.0 has left it

  def test_tracking_servo_is_untouched(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 2.0, [1.9] * 4)
    assert self._step(cc, mod, cs, ctrl, 3.0, 1.95) == pytest.approx(2.1)   # STEER_DELTA_UP only
    assert self._step(cc, mod, cs, ctrl, 3.0, 2.05) == pytest.approx(2.2)

  def test_opposite_sign_report_allows_the_margin_only(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, 1.0, [-0.5] * 4)
    assert self._step(cc, mod, cs, ctrl, 2.0, -0.5) == pytest.approx(0.875)

  def test_negative_direction_mirrors(self, monkeypatch):
    cc, mod, _, cs, ctrl = self._setup(monkeypatch, -9.3, [-8.4] * 4)
    assert self._step(cc, mod, cs, ctrl, -9.6, -8.4) == pytest.approx(-9.275)


class TestServoRearm:
  """The servo latches its soft-off: once CAN_rx_validate_tick has missed the
  command stream (5 frames) it sets CONTROL_STATUS bit2 and ignores every
  TorqueControl frame until it receives an Off (firmware Msg.h: "Command Off
  after SoftOff to re-enable control"; StepperCtrl_setMotionMode clears
  enableSoftOff only in STEPCTRL_OFF). Until now the controller kept sending
  TorqueControl into the dead servo and the only way out was the 10-frame
  steerFaultTemporary debounce dropping latActive, then SoftOff frames that
  wait for the servo's own 2 Nm/s decay to reach zero before the Off goes out:
  990 ms of dead steering on route 4f7 s0, 110 ms per event on 4f7 s13. The
  logged Off -> bit-clear lag is under one 10 ms frame.

  The re-arm: while lateral is active and the status shows the soft-off bit,
  send one Off frame (mode 0 carries zero torque and is always passed by the
  panda), restart the torque ramp from zero (the panda's rate base is zero
  after the violation that caused the soft-off, so anything above 0.25 Nm would
  be rejected again) and hold off re-checking the bit for a few frames while
  the status catches up.
  """

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _setup(self, monkeypatch, last_nm=2.0):
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod, sent = _make_servo_cc(monkeypatch)
    cc.apply_torque_last = last_nm
    cs = make_stalk_carstate(szl_counter=0)
    cs.out.steeringRateDeg = 0.0
    ctrl = make_stalk_carcontrol(accel=0.0, v_target=24.0)
    ctrl.latActive = True
    self._t = 0
    return cc, mod, sent, cs, ctrl

  def _step(self, cc, mod, sent, cs, ctrl, soft_off, demand_nm=2.5, reported_nm=0.0):
    cs.servo_soft_off = soft_off
    cs.out.steeringTorqueEps = reported_nm
    ctrl.actuators.torque = demand_nm / mod.CarControllerParams.STEER_MAX
    self._t += 10_000_000
    out, _ = cc.update(ctrl, cs, self._t)
    return sent[-1], out.torqueOutputCan

  def test_soft_off_bit_sends_one_off_frame(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    frame, out = self._step(cc, mod, sent, cs, ctrl, soft_off=True)
    assert frame == (mod.SteeringModes.Off, 0)
    assert mod.SteeringModes.Off.value == 0      # the mode the panda never checks
    assert out == 0                              # visible in carOutput as the re-arm marker
    assert cc.servo_rearms == 1

  def test_torque_resumes_from_zero_within_the_panda_rate(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    self._step(cc, mod, sent, cs, ctrl, soft_off=True)
    frame, out = self._step(cc, mod, sent, cs, ctrl, soft_off=False)
    assert frame == (mod.SteeringModes.TorqueControl, pytest.approx(0.1))
    assert out == pytest.approx(0.1)
    # panda rate base is 0 after the violation: every step must stay under
    # max_rate_up (2 units x 0.125 Nm) or the cascade starts again
    assert mod.CarControllerParams.STEER_DELTA_UP <= 0.25
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=False)
    assert frame == (mod.SteeringModes.TorqueControl, pytest.approx(0.2))

  def test_holdoff_lets_the_status_catch_up(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    self._step(cc, mod, sent, cs, ctrl, soft_off=True)
    for i in range(mod.REARM_HOLDOFF_FRAMES):
      # the bit still reads set while the Off propagates: keep commanding torque
      frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=True)
      assert frame == (mod.SteeringModes.TorqueControl, pytest.approx(0.1 * (i + 1)))
    assert cc.servo_rearms == 1
    # still latched after the holdoff: send Off again
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=True)
    assert frame == (mod.SteeringModes.Off, 0)
    assert cc.servo_rearms == 2

  def test_holdoff_is_shorter_than_the_fault_debounce(self, monkeypatch):
    # a latch the re-arm cannot clear must still surface as steerFaultTemporary
    # (carstate: 10 consecutive raw-fault frames), so the second Off goes out
    # before that, not instead of it
    _, mod, _, _, _ = self._setup(monkeypatch)
    assert 1 <= mod.REARM_HOLDOFF_FRAMES < 10

  def test_holdoff_expires_quietly_once_the_bit_cleared(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    self._step(cc, mod, sent, cs, ctrl, soft_off=True)
    for _ in range(mod.REARM_HOLDOFF_FRAMES + 2):
      frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=False)
      assert frame[0] == mod.SteeringModes.TorqueControl
    assert cc.servo_rearms == 1

  def test_no_soft_off_is_the_normal_path(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    frame, out = self._step(cc, mod, sent, cs, ctrl, soft_off=False, reported_nm=2.0)
    assert frame == (mod.SteeringModes.TorqueControl, pytest.approx(2.1))
    assert cc.servo_rearms == 0

  def test_not_while_lateral_is_off(self, monkeypatch):
    # we commanded the SoftOff ourselves: the normal SoftOff -> Off exit clears it
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    ctrl.latActive = False
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=True, reported_nm=0.0)
    assert frame == (mod.SteeringModes.SoftOff, pytest.approx(2.0))
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=True, reported_nm=0.0)
    assert frame == (mod.SteeringModes.Off, 0)
    assert cc.servo_rearms == 0

  def test_quick_reengage_into_a_latched_servo(self, monkeypatch):
    # disengage for one frame (SoftOff latches the servo), re-engage before the
    # Off went out: without the re-arm the servo stays dead until the next
    # steerFaultTemporary
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    ctrl.latActive = False
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=False, reported_nm=1.5)
    assert frame[0] == mod.SteeringModes.SoftOff
    ctrl.latActive = True
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=True, reported_nm=1.0)
    assert frame == (mod.SteeringModes.Off, 0)
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=False, reported_nm=0.0)
    assert frame == (mod.SteeringModes.TorqueControl, pytest.approx(0.1))

  def test_rearm_resets_the_spin_hold(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    cc.spin_hold = True
    self._step(cc, mod, sent, cs, ctrl, soft_off=True)
    assert not cc.spin_hold

  def test_disengage_resets_the_holdoff(self, monkeypatch):
    cc, mod, sent, cs, ctrl = self._setup(monkeypatch)
    self._step(cc, mod, sent, cs, ctrl, soft_off=True)          # Off, holdoff armed
    ctrl.latActive = False
    self._step(cc, mod, sent, cs, ctrl, soft_off=False)         # Off (apply_torque_last is 0)
    ctrl.latActive = True
    frame, _ = self._step(cc, mod, sent, cs, ctrl, soft_off=True)
    assert frame == (mod.SteeringModes.Off, 0)                  # no stale holdoff
    assert cc.servo_rearms == 2


class TestLaneChangeConfirmation:
  """Lane change is confirmed by the steering-wheel button only, never by the gas pedal.
  openpilot's desire helper confirms on steeringPressed with steeringTorque signed toward the blinker."""

  def _cs(self):
    return importlib.import_module('bmw.carstate')

  def test_button_with_left_blinker_confirms_left(self):
    assert self._cs().lane_change_torque(button=True, left_blinker=True, right_blinker=False) == 1

  def test_button_with_right_blinker_confirms_right(self):
    assert self._cs().lane_change_torque(button=True, left_blinker=False, right_blinker=True) == -1

  def test_no_button_no_confirmation(self):
    assert self._cs().lane_change_torque(button=False, left_blinker=True, right_blinker=False) == 0
    assert self._cs().lane_change_torque(button=False, left_blinker=False, right_blinker=True) == 0

  def test_button_without_blinker_no_confirmation(self):
    assert self._cs().lane_change_torque(button=True, left_blinker=False, right_blinker=False) == 0

  def test_gas_is_not_a_confirmation_input(self):
    import inspect
    assert 'gas' not in ' '.join(inspect.signature(self._cs().lane_change_torque).parameters)


class TestMinus5PhaseGate:
  """Change A: the second minus5 frame is kept only when frame 1 went out
  within MINUS5_PRETICK_S of SZL's next idle tick, or the anchor is stale.
  Routes 531-53a: frame 1 is what DCC acts on; the two-step groups all had
  SZL's idle frame between our two frames. The budget is per decision."""

  KPH = 1 / 3.6
  STEP = 0.01
  ACTION = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _drive(self, ticks, t0, until=0.5, accel=-1.2, sp=86.0, respond=False):
    """Steady 86 km/h, braking asked from t0. `ticks` are the times SZL's
    counter advances (10 ms grid). Returns (frames, ticks) with frames =
    [(t, action name or None)] for every 0x194 frame after t0. With respond
    the setpoint readback follows minus5 (grid snap) 0.13 s after frame 1."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = _make_cc()
    v_ego = 86.0 * self.KPH
    ticks = sorted(round(x, 2) for x in ticks)
    t, szl, frames = 0.0, 0, []
    land_at, land_to = None, None
    while t < t0 + until:
      t = round(t + self.STEP, 2)
      if t in ticks:
        szl = (szl + 1) % 15
      if land_at is not None and t >= land_at:
        sp, land_at = land_to, None
      a = 0.0 if t < t0 else accel
      vt = v_ego + (0.0 if t < t0 else accel * (t - t0))
      _, msgs = cc.update(make_stalk_carcontrol(a, vt),
                          make_stalk_carstate(szl, v_ego=v_ego, setpoint=sp * self.KPH),
                          int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr != 404 or t < t0:
          continue
        names = [self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)]
        frames.append((t, names[0] if names else None))
        if respond and names == ['minus5'] and land_at is None:
          land_at, land_to = t + 0.13, round(10 * ((round(sp + 2) - 1) // 10) - 2.0)
    return frames, ticks

  @staticmethod
  def _groups(frames):
    """minus5 groups: [(t_first, n_frames)] split on a gap over 0.12 s."""
    out = []
    for t, n in frames:
      if n != 'minus5':
        continue
      if out and t - out[-1][2] <= 0.12:
        out[-1][1] += 1
        out[-1][2] = t
      else:
        out.append([t, 1, t])
    return [(g[0], g[1]) for g in out]

  @staticmethod
  def _to_tick(t1, ticks):
    """Time to SZL's next tick as the controller predicts it at t1: from the
    last counter advance at or before t1 (the anchor), one period on."""
    ticks = [round(x, 2) for x in ticks]
    last = max(x for x in ticks if x <= t1 + 1e-9)
    el = round(t1 - last, 3)
    return round(0.2 - el % 0.2, 3)

  def _regular(self, shift, end=3.0):
    return [shift + 0.2 * k for k in range(int(end / 0.2))]

  def test_far_from_the_tick_sends_one_frame(self):
    """(a) frame 1 more than 25 ms before SZL's tick: exactly one minus5."""
    seen = set()
    for shift_cs in range(0, 20):
      ticks = self._regular(shift_cs / 100)
      frames, _ = self._drive(ticks, t0=1.0)
      g = self._groups(frames)
      assert g, (shift_cs, frames)
      tt = self._to_tick(g[0][0], ticks)
      if tt > 0.025:
        seen.add(shift_cs)
        assert g[0][1] == 1, (shift_cs, tt, frames)
    assert len(seen) >= 8, seen

  def test_just_before_the_tick_keeps_two_frames(self):
    """(b) frame 1 sent <= 25 ms before SZL's tick: two frames, as before."""
    seen = set()
    for shift_cs in range(0, 20):
      ticks = self._regular(shift_cs / 100)
      frames, _ = self._drive(ticks, t0=1.0)
      g = self._groups(frames)
      assert g, (shift_cs, frames)
      tt = self._to_tick(g[0][0], ticks)
      if tt <= 0.025:
        seen.add(shift_cs)
        assert g[0][1] == 2, (shift_cs, tt, frames)
    assert seen, "setup: no phase put frame 1 inside the window"

  def test_stale_anchor_keeps_two_frames_in_every_phase(self):
    """(b) an anchor older than MINUS5_ANCHOR_MAX_AGE_S is not trusted: two
    frames whatever the (extrapolated) phase."""
    import bmw.carcontroller as mod
    assert mod.MINUS5_ANCHOR_MAX_AGE_S == 3.0 and mod.MINUS5_PRETICK_S == 0.025
    for off_cs in range(0, 20):
      # Counter advances stop at t=0.4; braking starts 3.6 s later.
      ticks = [0.2, 0.4]
      frames, _ = self._drive(ticks, t0=4.0 + off_cs / 100)
      g = self._groups(frames)
      assert g and g[0][1] == 2, (off_cs, frames)

  def test_fresh_anchor_just_inside_the_age_limit_still_gates(self):
    """Anchor 2.5 s old (fresh): the phase gate applies. Last counter advance
    at 1.0, braking asked at 3.5; ticks stop, so phase is extrapolated."""
    counts = set()
    for off_cs in range(0, 20):
      frames, _ = self._drive([0.2, 0.4, 0.6, 0.8, 1.0], t0=3.5 + off_cs / 100)
      g = self._groups(frames)
      assert g, (off_cs, frames)
      counts.add(g[0][1])
    assert counts == {1, 2}, counts

  def test_budget_is_per_decision(self):
    """(c) the budget is set per slot decision and resets with it. SZL's tick
    grid is shifted twice mid-drive (a 0.22 s gap, then a 0.14 s gap), so
    successive decisions of one braking episode see different phases: one
    frame, one frame, two (frame 1 0.01 s before the tick), then one again.
    A 1-frame budget never carries into the next decision, nor a 2-frame one."""
    import bmw.carcontroller as mod
    ticks = [0.2 * k for k in range(5)]
    ticks += [ticks[-1] + 0.22 + 0.2 * k for k in range(3)]
    ticks += [ticks[-1] + 0.14 + 0.2 * k for k in range(15)]
    frames, ticks = self._drive(ticks, t0=1.0, until=1.7, accel=-2.5, sp=135.0,
                                respond=True)
    groups = self._groups(frames)
    assert [n for _, n in groups][:4] == [1, 1, 2, 1], groups
    for t1, n in groups[:4]:
      assert n == (2 if self._to_tick(t1, ticks) <= mod.MINUS5_PRETICK_S else 1), (t1, n)

  def test_budget_starts_at_the_in_window_value(self):
    """The attribute the command selection reads is armed with
    MINUS5_ASSERT_FRAMES (the in-window budget) before any decision."""
    import bmw.carcontroller as mod
    cc, _ = _make_cc()
    assert mod.MINUS5_ASSERT_FRAMES == 2
    assert cc.slot_frame_budget == mod.MINUS5_ASSERT_FRAMES


class TestBrakingHoldOffset:
  """Change B: braking targets for small asks keep DCC's hold offset, faded
  out by -HOLD_OFFSET_FADE m/s². Route 53a seg 50-52: 88 -> 91 -> 88 at a flat
  vTarget."""

  KPH = 1 / 3.6
  STEP = 0.01
  ACTION = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  @staticmethod
  def _old(mod, v_target, v_current, accel):
    bias = max(min(accel, 0.0) / mod.K_DCC, -mod.SETPOINT_BIAS_MAX) / 3.6
    return min(v_target, v_current + bias)

  def test_offset_values(self):
    """(e) +1.0 km/h at -0.04, +0.78 at -0.1; gone at -0.3 and beyond."""
    import bmw.carcontroller as mod
    assert mod.HOLD_OFFSET_FADE == 0.3
    assert mod.hold_offset_kmh(-0.04) == pytest.approx(1.17 * (1 - 0.04 / 0.3))
    assert mod.hold_offset_kmh(-0.04) == pytest.approx(1.0, abs=0.02)
    assert mod.hold_offset_kmh(-0.1) == pytest.approx(0.78)
    assert mod.hold_offset_kmh(0.0) == pytest.approx(mod.DCC_HOLD_OFFSET_KMH)
    assert mod.hold_offset_kmh(0.2) == pytest.approx(mod.DCC_HOLD_OFFSET_KMH)  # positive blip
    for a in (-0.3, -0.45, -0.6, -2.0):
      assert mod.hold_offset_kmh(a) == 0.0
    # continuous at the fade edge, never above the plant offset
    assert mod.hold_offset_kmh(-0.2999) < 1e-3
    assert all(0.0 <= mod.hold_offset_kmh(-x / 100) <= mod.DCC_HOLD_OFFSET_KMH
               for x in range(0, 100))

  def _drive(self, accel, setpoint_kmh, v_ego_kmh, vt_kmh, dur):
    """Braking latched (vTarget below the car), setpoint pinned at the
    readback; returns the set of decel actions sent."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = _make_cc()
    cc.setpoint_braking = True
    cc.setpoint_handback_kmh = setpoint_kmh
    v_ego = v_ego_kmh * self.KPH
    t, szl, acts = 0.0, 0, set()
    while t < dur:
      t = round(t + self.STEP, 2)
      if abs(t / 0.2 - round(t / 0.2)) < 1e-9:
        szl = (szl + 1) % 15
      _, msgs = cc.update(make_stalk_carcontrol(accel, vt_kmh * self.KPH),
                          make_stalk_carstate(szl, v_ego=v_ego, setpoint=setpoint_kmh * self.KPH),
                          int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr == 404:
          acts |= {self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)}
    return acts, cc

  def test_flat_vtarget_loop_does_not_fire_at_a_tiny_ask(self):
    """(f) 88 -> 91 -> 88: setpoint 91, v 88.2, vT 88, accel -0.04, latched:
    no minus frame in 1 s. Without the offset the 3.1 km/h error opened the
    gate."""
    acts, cc = self._drive(-0.04, 91.0, 88.2, 88.0, 1.0)
    assert cc.setpoint_braking
    assert not acts & {'minus1', 'minus5'}, acts

  def test_same_state_at_a_real_ask_still_brakes(self):
    """(f) from the same state at accel -0.5 minus commands as before."""
    acts, _ = self._drive(-0.5, 91.0, 88.2, 88.0, 1.0)
    assert acts & {'minus1', 'minus5'}, acts

  def test_old_law_would_have_fired_in_the_flat_loop(self):
    """The (f) state really was over the gate before: guards the test."""
    import bmw.carcontroller as mod
    old = self._old(mod, 88.0 * self.KPH, 88.2 * self.KPH, -0.04) * 3.6
    assert 91.0 - old > mod.SETPOINT_DEADZONE
    new = old + mod.hold_offset_kmh(-0.04)
    assert 91.0 - new < mod.SETPOINT_DEADZONE


class TestSmallAskLiftFade:
  """Routes 53b/53e: the accel-side lift at aT ~ +0.1 put the setpoint about
  1.6 km/h past vTarget (0.4 past its hold point); the aT / K_DCC_UP term fades
  in linearly up to ACCEL_LIFT_FADE."""

  KPH = 1 / 3.6
  STEP = 0.01
  ACTION = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    self._mp = monkeypatch

  @staticmethod
  def _old(mod, v_target, v_current, accel):
    gap = min(accel / mod.K_DCC_UP + mod.DCC_HOLD_OFFSET_KMH, mod.ACCEL_BIAS_MAX)
    return max(v_target, v_current + gap / 3.6)

  def _run(self, accel, setpoint_kmh, v_ego_kmh, vt_kmh, dur, fade=None):
    """Returns the list of actions sent (one entry per TX frame)."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()
    if fade is not None:
      self._mp.setattr(mod, 'ACCEL_LIFT_FADE', fade)
    t, szl, acts = 0.0, 0, []
    # 1 s settled at vT = vEgo (accel 0), then the step to vT: the concordance
    # gate needs vTarget's trend, as in the other accel-side harnesses.
    for a, vt, n in ((0.0, v_ego_kmh, 100), (accel, vt_kmh, int(round(dur / self.STEP)))):
      for _ in range(n):
        t = round(t + self.STEP, 2)
        if abs(t / 0.2 - round(t / 0.2)) < 1e-9:
          szl = (szl + 1) % 15
        _, msgs = cc.update(make_stalk_carcontrol(a, vt * self.KPH),
                            make_stalk_carstate(szl, v_ego=v_ego_kmh * self.KPH,
                                                setpoint=setpoint_kmh * self.KPH),
                            int(round(t * 1e9)))
        for addr, dat, _bus in msgs:
          if addr == 404 and t > 1.0:
            acts.extend(self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b))
    return acts

  def test_steady_cruise_target_fades_the_lift(self):
    import bmw.carcontroller as mod
    v_ego, vt = 25.0 * self.KPH, 25.6 * self.KPH
    t = mod.accel_lift_target(vt, v_ego, 0.1)
    want = max(vt, v_ego + (0.1 / 0.107 / 3 + 1.17) * self.KPH)
    assert t == pytest.approx(want)
    assert t < self._old(mod, vt, v_ego, 0.1) - 0.5 * self.KPH

  def test_plus1_stops_at_the_faded_target(self):
    """Readback 26.7: faded target 26.48 -> no plus1; old law 27.10 would."""
    assert 'plus1' not in self._run(0.1, 26.7, 25.0, 25.6, 1.0)
    old = self._run(0.1, 26.7, 25.0, 25.6, 1.0, fade=1e-9)
    assert 'plus1' in old, old
    assert 'plus1' in self._run(0.1, 26.3, 25.0, 25.6, 1.0)

  def test_identical_to_old_law_from_the_fade_width_up(self):
    import bmw.carcontroller as mod
    for ve in (10.0, 25.0, 80.0):
      for d in (0.6, 1.0, 3.0, 10.0):
        for a in (0.3, 0.31, 0.5, 1.0, 2.0, 5.0):
          v, vt = ve * self.KPH, (ve + d) * self.KPH
          assert mod.accel_lift_target(vt, v, a) == pytest.approx(self._old(mod, vt, v, a))

  def test_never_below_vtarget(self):
    import bmw.carcontroller as mod
    for ve in (10.0, 25.0, 80.0):
      for d in (0.51, 0.6, 0.93, 1.0, 2.0, 5.0, 20.0):
        for a in (0.001, 0.05, 0.1, 0.11, 0.3, 1.0, 2.0):
          vt = (ve + d) * self.KPH
          assert mod.accel_lift_target(vt, ve * self.KPH, a) >= vt - 1e-12

  def test_continuous_in_accel_at_the_fade_width(self):
    import bmw.carcontroller as mod
    v_ego, vt = 25.0 * self.KPH, 25.6 * self.KPH
    w = mod.ACCEL_LIFT_FADE
    lo = mod.accel_lift_target(vt, v_ego, w - 1e-6)
    hi = mod.accel_lift_target(vt, v_ego, w + 1e-6)
    assert abs(hi - lo) < 1e-5
    prev = mod.accel_lift_target(vt, v_ego, 0.0001)
    for i in range(1, 400):
      cur = mod.accel_lift_target(vt, v_ego, i / 400.0)
      assert abs(cur - prev) < 0.2 * self.KPH
      assert cur >= prev - 1e-12
      prev = cur

  def test_braking_episode_unaffected(self):
    """A latched braking episode sends the same frames with the fade off."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    for accel, sp, ve, vt in ((-0.5, 91.0, 88.2, 88.0), (-0.04, 91.0, 88.2, 88.0)):
      seqs = []
      for fade in (None, 1e-9):
        cc, m = _make_cc()
        if fade is not None:
          self._mp.setattr(m, 'ACCEL_LIFT_FADE', fade)
        cc.setpoint_braking = True
        cc.setpoint_handback_kmh = sp
        t, szl, seq = 0.0, 0, []
        while t < 1.5:
          t = round(t + self.STEP, 2)
          if abs(t / 0.2 - round(t / 0.2)) < 1e-9:
            szl = (szl + 1) % 15
          _, msgs = cc.update(make_stalk_carcontrol(accel, vt * self.KPH),
                              make_stalk_carstate(szl, v_ego=ve * self.KPH,
                                                  setpoint=sp * self.KPH),
                              int(round(t * 1e9)))
          seq.append([(a, bytes(d)) for a, d, _b in msgs])
        seqs.append(seq)
      assert seqs[0] == seqs[1]
      if accel == -0.5:
        assert any(seqs[0]), "the real-ask scenario must produce frames"

  def test_shortfall_bounded_to_0p70_kmh(self):
    import bmw.carcontroller as mod
    worst = 0.0
    for ve in (10.0, 30.0, 90.0):
      for d in (0.51, 0.7, 1.0, 2.0, 4.0):
        for i in range(1, 300):
          a = i / 1000.0
          v, vt = ve * self.KPH, (ve + d) * self.KPH
          short = (self._old(mod, vt, v, a) - mod.accel_lift_target(vt, v, a)) * 3.6
          assert short >= -1e-9
          worst = max(worst, short)
    assert worst <= 0.70 + 1e-3


class TestSustainedAskFullLift:
  """Routes 545/546: the fade cut delivery of sustained small asks (catch-up,
  56-63 % of small-ask time is asks older than 3 s) from 0.83-0.93 to
  0.63-0.67, while 80/96 (before) and 60/71 (fade) flips fired their up leg
  within 2 s of the positive ask starting. The fade holds for the first
  ACCEL_LIFT_FADE_HOLD s of a positive ask, then ramps to the full lift over
  ACCEL_LIFT_FADE_RAMP s."""

  KPH = 1 / 3.6
  STEP = 0.01

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  @staticmethod
  def _old(mod, v_target, v_current, accel):
    gap = min(accel / mod.K_DCC_UP + mod.DCC_HOLD_OFFSET_KMH, mod.ACCEL_BIAS_MAX)
    return max(v_target, v_current + gap / 3.6)

  @staticmethod
  def _faded(mod, v_target, v_current, accel):
    lift = accel / mod.K_DCC_UP * min(1.0, accel / mod.ACCEL_LIFT_FADE)
    return max(v_target, v_current + min(lift + mod.DCC_HOLD_OFFSET_KMH, mod.ACCEL_BIAS_MAX) / 3.6)

  def test_constants(self):
    import bmw.carcontroller as mod
    assert mod.ACCEL_LIFT_FADE_HOLD == 2.0
    assert mod.ACCEL_LIFT_FADE_RAMP == 1.0

  def test_fresh_ask_keeps_the_fade(self):
    import bmw.carcontroller as mod
    for ve, d in ((25.0, 0.6), (80.0, 1.0)):
      v, vt = ve * self.KPH, (ve + d) * self.KPH
      for a in (0.02, 0.1, 0.15, 0.25):
        for age in (0.0, 1.0, 1.99, 2.0):
          assert mod.accel_lift_target(vt, v, a, age) == pytest.approx(self._faded(mod, vt, v, a))
      # default age = fresh ask
      assert mod.accel_lift_target(vt, v, 0.1) == pytest.approx(self._faded(mod, vt, v, 0.1))

  def test_sustained_ask_gets_the_full_lift(self):
    import bmw.carcontroller as mod
    for ve, d in ((25.0, 0.6), (80.0, 1.0)):
      v, vt = ve * self.KPH, (ve + d) * self.KPH
      for a in (0.02, 0.1, 0.15, 0.25, 0.5):
        for age in (3.0, 5.0, 60.0):
          assert mod.accel_lift_target(vt, v, a, age) == pytest.approx(self._old(mod, vt, v, a))

  def test_ramp_is_linear_in_age(self):
    import bmw.carcontroller as mod
    v, vt, a = 25.0 * self.KPH, 25.6 * self.KPH, 0.1
    lo, hi = self._faded(mod, vt, v, a), self._old(mod, vt, v, a)
    assert mod.accel_lift_target(vt, v, a, 2.5) == pytest.approx((lo + hi) / 2)
    prev = mod.accel_lift_target(vt, v, a, 0.0)
    for i in range(1, 401):
      cur = mod.accel_lift_target(vt, v, a, i / 100.0)
      assert cur >= prev - 1e-12
      assert cur - prev < 0.02 * self.KPH   # <= 0.7 km/h per second, 10 ms steps
      prev = cur

  def test_bounds_hold_at_every_age(self):
    import bmw.carcontroller as mod
    for ve in (10.0, 30.0, 90.0):
      for d in (0.51, 1.0, 4.0):
        v, vt = ve * self.KPH, (ve + d) * self.KPH
        for i in range(1, 300, 7):
          a = i / 1000.0
          for age in (0.0, 2.3, 2.7, 9.0):
            t = mod.accel_lift_target(vt, v, a, age)
            assert t >= vt - 1e-12
            assert self._faded(mod, vt, v, a) - 1e-12 <= t <= self._old(mod, vt, v, a) + 1e-12

  def _run(self, phases, setpoint_kmh=26.7, v_ego_kmh=25.0, gas_at=None):
    """phases: list of (accel, vt_kmh, seconds) after a 1 s settle at vT = vEgo.
    Returns [(t, action)] for TX frames after the settle, and the controller."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()
    act_bits = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}
    t, szl, out = 0.0, 0, []
    for a, vt, dur in [(0.0, v_ego_kmh, 1.0)] + phases:
      for _ in range(int(round(dur / self.STEP))):
        t = round(t + self.STEP, 2)
        if abs(t / 0.2 - round(t / 0.2)) < 1e-9:
          szl = (szl + 1) % 15
        cs = make_stalk_carstate(szl, v_ego=v_ego_kmh * self.KPH, setpoint=setpoint_kmh * self.KPH)
        if gas_at is not None and gas_at[0] <= t < gas_at[1]:
          cs.out.gasPressed = True
        _, msgs = cc.update(make_stalk_carcontrol(a, vt * self.KPH), cs, int(round(t * 1e9)))
        for addr, dat, _bus in msgs:
          if addr == 404 and t > 1.0:
            out.extend((t, n) for b, n in act_bits.items() if dat[2] & (1 << b))
    return out, cc

  def test_sustained_small_ask_sends_plus1_after_the_hold(self):
    """Readback 26.7, vEgo 25.0, vT 25.6, aT 0.1: faded target 26.48 (no
    plus1), full lift 27.10 (plus1) — reached once the ask is ~2.5 s old."""
    acts, _ = self._run([(0.1, 25.6, 4.0)])
    plus = [t for t, n in acts if n == 'plus1']
    assert plus, acts
    assert min(plus) >= 1.0 + 2.0
    assert not [n for _, n in acts if n != 'plus1']

  def test_dip_in_the_ask_restarts_the_hold(self):
    acts, _ = self._run([(0.1, 25.6, 1.9), (0.0, 25.6, 0.05), (0.1, 25.6, 1.9)])
    assert 'plus1' not in [n for _, n in acts]

  def test_age_tracks_and_resets(self):
    _, cc = self._run([(0.1, 25.6, 1.5)])
    assert cc.accel_ask_age == pytest.approx(1.5, abs=0.02)
    _, cc = self._run([(0.1, 25.6, 1.5), (-0.1, 25.6, 0.05)])
    assert cc.accel_ask_age == 0.0
    # gas press restarts the hold
    _, cc = self._run([(0.1, 25.6, 3.0)], gas_at=(2.0, 2.5))
    assert cc.accel_ask_age == pytest.approx(1.5, abs=0.02)

  def test_disengaged_has_no_age(self):
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, _ = _make_cc()
    for i in range(1, 400):
      cc.update(make_stalk_carcontrol(0.1, 25.6 * self.KPH, enabled=False),
                make_stalk_carstate(i // 20 % 15, v_ego=25 * self.KPH, setpoint=26.7 * self.KPH),
                int(i * 1e7))
    assert cc.accel_ask_age == 0.0


class TestHardAskMinus5:
  """Rule A (DESIGN.md: "Hard asks let minus5 land within the deadzone"): while
  braking at accel <= MINUS5_HARD_ASK, minus5 may land up to SETPOINT_DEADZONE
  past the current target, if the error left after pending is itself at least
  the deadzone, the landing clears the floor and the depth cap. Shallower asks
  keep the old guard (drop <= err)."""

  KPH = 1 / 3.6
  STEP = 0.01
  SZL_TICK = 0.2
  ACTION = {0: 'plus1', 1: 'plus5', 2: 'minus1', 3: 'minus5', 4: 'cancel'}
  HARD = -1.0

  @pytest.fixture(autouse=True)
  def _mocks(self, monkeypatch):
    from test_helpers import make_carcontroller_mocks
    for mod_name, mod_mock in make_carcontroller_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)
    for mod_name, mod_mock in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  def _first_slot(self, accel, err, drop, vt_below=2.0, floor_kmh=None,
                  v_ego_override=None, commanding=False):
    """Pin the setpoint and report the actions sent in the first ~0.5 s of
    braking. The setpoint is chosen so minus5 would drop exactly `drop` km/h
    (cluster = sp + 2, landing = next multiple of 10 below) and v_ego so the
    error against the braking target is `err`; vTarget sits `vt_below` under
    the car (the concordance gate's second estimate)."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    cc, mod = _make_cc()
    if floor_kmh is not None:
      cc.min_cruise_setpoint = floor_kmh * self.KPH
    # cluster value whose minus5 drop is `drop` (cluster 10k+drop -> 10k)
    sp = 70.0 + drop - 2.0
    assert sp - mod.minus5_landing_kmh(sp) == pytest.approx(drop)
    bias = min(-accel / mod.K_DCC, mod.SETPOINT_BIAS_MAX)
    # err = sp - (v - bias + hold) when vTarget is not the binding term
    v_ego = sp - err + bias + mod.hold_offset_kmh(accel)
    if v_ego_override is not None:
      v_ego = v_ego_override
    cc.setpoint_commanding = commanding
    acts, t = set(), 0.0
    for i in range(50):
      t += self.STEP
      vt = (v_ego - vt_below) * self.KPH
      _, msgs = cc.update(make_stalk_carcontrol(accel, vt),
                          make_stalk_carstate(i % 15, v_ego=v_ego * self.KPH,
                                              setpoint=sp * self.KPH),
                          int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr == 404:
          acts |= {self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)}
    return acts, cc, v_ego, sp

  def test_threshold_default(self):
    import bmw.carcontroller as mod
    assert mod.MINUS5_HARD_ASK == -0.8

  def test_hard_ask_lets_minus5_land_inside_the_deadzone(self):
    # err 7, drop 10: overshoot 3 = SETPOINT_DEADZONE, allowed
    acts, cc, _, _ = self._first_slot(self.HARD, err=7.0, drop=10.0)
    assert cc.setpoint_braking
    assert 'minus5' in acts, acts
    assert cc.setpoint_pending == pytest.approx(10.0, abs=0.01)

  def test_overshoot_beyond_the_deadzone_is_blocked(self):
    acts, _, _, _ = self._first_slot(self.HARD, err=6.0, drop=10.0)
    assert 'minus5' not in acts, acts

  def test_shallow_ask_keeps_the_old_guard(self):
    acts, cc, _, _ = self._first_slot(-0.5, err=7.0, drop=10.0)
    assert cc.setpoint_braking
    assert 'minus5' not in acts, acts

  def test_old_guard_still_fires_exactly_as_before(self):
    # drop <= err, shallow ask and hard ask both
    for accel in (-0.5, self.HARD):
      acts, _, _, _ = self._first_slot(accel, err=7.0, drop=5.0)
      assert 'minus5' in acts, (accel, acts)

  def test_no_plus1_within_two_seconds_of_a_rule_fired_minus5(self):
    """Constant aT -1.0, vTarget tracking the slowing car (3 km/h/s): the
    rule's landing sits <= deadzone past the target, and restore only acts
    past the deadzone, so no plus1 follows."""
    from test_helpers import make_stalk_carstate, make_stalk_carcontrol
    import bmw.carcontroller as mod
    cc, _ = _make_cc()
    v0, sp_true = 80.0, 78.0     # cluster 80 -> minus5 drops 10
    t, szl, tobs, sp_obs = 0.0, 0, 0.0, sp_true
    queued, slot_acts, sent = [], set(), []
    for _ in range(int(6.0 / self.STEP)):
      t += self.STEP
      v = v0 - 3.0 * max(0.0, t - 1.0)              # slows 3 km/h/s from t=1
      a = 0.0 if t < 1.0 else self.HARD
      vt = (v - (0.0 if t < 1.0 else 1.5)) * self.KPH
      if abs(t / self.SZL_TICK - round(t / self.SZL_TICK)) < 1e-9:
        szl = (szl + 1) % 15
        for n in ('minus5', 'minus1', 'plus5', 'plus1'):
          if n in slot_acts:
            queued.append((t + 0.13, n)); break
        slot_acts = set()
      while queued and queued[0][0] <= t:
        n = queued.pop(0)[1]
        sp_true = max(0.0, mod.minus5_landing_kmh(sp_true) if n == 'minus5'
                      else sp_true + {'minus1': -1.0, 'plus1': 1.0, 'plus5': 5.0}[n])
      if t - tobs >= 0.2:
        tobs, sp_obs = t, sp_true
      _, msgs = cc.update(make_stalk_carcontrol(a, vt),
                          make_stalk_carstate(szl, v_ego=v * self.KPH,
                                              setpoint=sp_obs * self.KPH),
                          int(round(t * 1e9)))
      for addr, dat, _bus in msgs:
        if addr == 404 and dat[2]:
          names = {self.ACTION[b] for b in self.ACTION if dat[2] & (1 << b)}
          slot_acts |= names
          sent.append((t, names))
    m5 = [t for t, n in sent if 'minus5' in n]
    assert m5, "expected the hard ask to draw a minus5"
    for tm in m5:
      late = [t for t, n in sent if 'plus1' in n and tm < t <= tm + 2.0]
      assert not late, f"plus1 at {late} within 2 s of minus5 at {tm:.2f}"

  def test_depth_cap_blocks_a_landing_past_veg_minus_15(self):
    # vTarget 13.5 under the car pulls the target below v - 12, where only the
    # cap stands between the rule and a deep landing. Landing 68, v 84 -> 69.
    acts, _, v, sp = self._first_slot(self.HARD, err=0, drop=10.0,
                                      v_ego_override=84.0, vt_below=13.5)
    import bmw.carcontroller as mod
    assert mod.minus5_landing_kmh(sp) < v - 15.0
    assert 'minus5' not in acts, acts
    # positive control: v 82 -> landing 68 >= 67, the rule fires
    acts, _, v, sp = self._first_slot(self.HARD, err=0, drop=10.0,
                                      v_ego_override=82.0, vt_below=13.5)
    assert mod.minus5_landing_kmh(sp) >= v - 15.0
    assert 'minus5' in acts, acts

  def test_min_cruise_setpoint_floor_blocks(self):
    acts, _, _, _ = self._first_slot(self.HARD, err=7.0, drop=10.0, floor_kmh=70.0)
    assert 'minus5' not in acts, acts

  def test_error_below_the_deadzone_never_fires_the_rule(self):
    # a tap in flight leaves err 2; drop 3 <= err + 3 would pass the overshoot
    # test but there is no evidence for a deep step
    for commanding in (False, True):
      acts, _, _, _ = self._first_slot(self.HARD, err=2.0, drop=3.0,
                                       commanding=commanding)
      assert 'minus5' not in acts, (commanding, acts)
