from collections import deque

from opendbc.car import Bus, DT_CTRL
from opendbc.car.lateral import apply_dist_to_meas_limits
from bmw import bmwcan
from bmw.bmwcan import SteeringModes, CruiseStalk
from bmw.values import CarControllerParams, CanBus, BmwFlags, CruiseSettings
from opendbc.car.interfaces import CarControllerBase
from opendbc.can import CANPacker
from opendbc.car.common.conversions import Conversions as CV


# DCC cruise-stalk control. The rationale and the measurements behind every
# constant below live in ../DESIGN.md, "DCC cruise-stalk control"; section
# names are cited as DESIGN.md: "<heading>".

# 0x194 counter machinery — DESIGN.md: "How DCC accepts 0x194" and "The
# counter machinery". Field-proven; do not tune without on-car verification.
# DCC suppresses SZL's frame by TIMING when ours lands just ahead of it, and
# the surviving stream must step exactly +1.
CRUISE_STALK_IDLE_TICK_STOCK = 0.2  # s — SZL's open-loop 5 Hz idle slot
HOLD_INTERVAL = 0.025         # nominal 40 Hz, measures 48 Hz on the 10 ms grid
SINGLE_INTERVAL = 0.050       # 20 Hz
PRE_TICK_LEAD = 0.015         # s — overwrite window before SZL's tick, >= 1 control cycle with jitter
BURST_LIVE_WINDOW = 0.5       # s — burst considered live until this long without TX

# Accel side — DESIGN.md: "DCC cruise-stalk control" (cadence encodes magnitude)
V_ERROR_DEADZONE = 0.5 / 3.6   # m/s — accel-side entry gate
ACCEL_HOLD_THRESHOLD = 0.3     # m/s² — HOLD above, SINGLE below
# The accel side inverts the plant too — DESIGN.md: "The accel side inverts the
# plant". 0.11.2's vTarget never implies more acceleration than aTarget, so it
# sits ~1 km/h ahead of the car, inside DCC's dead band. Measured refit over
# 518/52c/529/51b: a = 0.107 x (readback - vEgo - 1.17 km/h), so the setpoint
# that delivers aTarget is vEgo + accel / K_DCC_UP + DCC_HOLD_OFFSET_KMH.
K_DCC_UP = 0.107               # m/s² per km/h of setpoint gap (measured, not shaded)
DCC_HOLD_OFFSET_KMH = 1.17     # readback above vEgo at zero accel
ACCEL_BIAS_MAX = 12.0          # km/h above vEgo, same bound as the decel side
# Small-ask lift fade — DESIGN.md: "Small-ask lift fade". Routes 53b/53e: every
# remaining setpoint flip contains an accel-side up leg fired at vT - vEgo ~
# 0.5 km/h, the V_ERROR_DEADZONE (vTarget leads the car by about 0.5 km/h in
# steady cruise). At aT ~ +0.1 the lift put the setpoint at about vEgo + 2.1
# km/h: about 1.6 km/h past vTarget (0.4 km/h past its hold point vT +
# DCC_HOLD_OFFSET_KMH), enough that the car overshot vT and the decel side took
# it back, a +-3 km/h cycle every 3-6 s.
# The lift's aT / K_DCC_UP term fades in linearly up to ACCEL_LIFT_FADE, so it
# is unchanged at aT >= 0.3; at aT 0.1 it is 0.31 km/h instead of 0.93. The
# shortfall is at most 0.70 km/h, at aT 0.15; max(vT, ...) stays (route 45c).
# An informal replay sim predicted flips -13 to -20 %, small-ask delivery -6 to
# -13 % (unvalidated).
ACCEL_LIFT_FADE = 0.3          # m/s² — ask at which the lift is fully in
# The fade holds only while the positive ask is fresh — DESIGN.md: "Small-ask
# lift fade" (sustained asks). Routes 545/546: 80/96 flips before the fade and
# 60/71 with it fired their up leg within 2 s of the ask turning positive, but
# 56-63 % of small-ask time is asks older than 3 s (catch-up), whose delivery
# the fade cut from 0.83-0.93 to 0.63-0.67. After ACCEL_LIFT_FADE_HOLD s of a
# positive ask the faded share of the lift ramps back in over
# ACCEL_LIFT_FADE_RAMP s (continuous, at most 0.7 km/h per second).
ACCEL_LIFT_FADE_HOLD = 2.0     # s — fresh-ask window that keeps the fade
ACCEL_LIFT_FADE_RAMP = 1.0     # s — then the full lift is back in

# Decel setpoint inverts the plant — DESIGN.md: "The setpoint is a torque
# request, not a speed". K_DCC is stiffer than the measured 0.0935 so every ask
# lands shallow of the plant; 0.12 over the first-cut 0.1 is a comfort choice.
K_DCC = 0.12                   # m/s² of DCC response per km/h of setpoint gap
SETPOINT_BIAS_MAX = 12.0       # km/h below v_target — plant floor −1.12 m/s²
# Small braking asks keep DCC's hold offset. Route 53a seg 50-52: 88 -> 91 -> 88
# minus5/plus1 loop at a flat vTarget. A setpoint at vEgo already brakes about
# -0.12 m/s² (DCC_HOLD_OFFSET_KMH below the zero-accel gap), so a near-zero ask
# aimed at vEgo asked for more braking than requested and the error reopened the
# gate. The offset fades out linearly by -HOLD_OFFSET_FADE: bounded at
# +DCC_HOLD_OFFSET_KMH, only for asks shallower than -0.3 m/s², continuous.
# DESIGN.md: "The setpoint is a torque request, not a speed" (hold offset).
HOLD_OFFSET_FADE = 0.3         # m/s² — ask at which the offset is gone

# Command gate: a Schmitt trigger — the full deadzone opens a braking episode,
# the narrow one keeps it open; restore always pays the full width.
# DESIGN.md: "Command selection" (one deadzone, both directions) and "The
# command gate is a Schmitt trigger".
SETPOINT_DEADZONE = 3.0        # km/h — how far off target before we command
SETPOINT_HOLD_DEADZONE = 1.0   # km/h — once an episode is under way

# Concordance gate: accel and vTarget's trend must agree in sign to take on or
# give up the braking bias; disagreement holds state. Only the sign of the
# vTarget delta is read. DV_WINDOW is the deque length, not a tuning knob.
# DESIGN.md: "Concordance gate — two estimates must agree".
DV_WINDOW = 0.30               # s — 6 modelV2 frames at 20 Hz
# Over the speed target vTarget is capped flat at v_cruise, so its trend never
# falls; a vTarget this far under the car is the second estimate agreeing.
# DESIGN.md: "Concordance gate — two estimates must agree".
BRAKE_LATCH_BELOW_KMH = 1.0

# Command selection: one decision per SZL slot, keyed on the setpoint error
# left after what is still in flight (setpoint_pending). minus1 is a 1 km/h
# step; minus5 snaps to a 10 km/h grid and is used only when the landing point
# does not pass the target. plus5 snaps up the same grid and is never sent.
# DESIGN.md: "Command selection — one decision per SZL slot", "±1 is a step;
# ±5 snaps to a grid", "±5 needs no threshold".
STEP5_GRID_KMH = 10.0         # DCC snaps to this grid on minus5 (and plus5)
STEP5_MIN_USEFUL_KMH = 2.0    # below this it is the ±1 command's job anyway
# Measured grid position in cruiseState.speed units (speed ≡ 8 mod 10). NOT
# CruiseSettings.CLUSTER_OFFSET, which is cosmetic — a test pins them apart.
STEP5_GRID_PHASE = 2.0        # km/h
# Held longer, DCC auto-repeats minus5 into a second grid step. Counted in
# frames, not seconds. DESIGN.md: "minus5 is released after frame 1 unless it
# went out just before SZL's tick".
MINUS5_ASSERT_FRAMES = 2      # frame budget when frame 2 may be needed, then release
# Phase-gated second frame. Routes 531-53a: frame 1 is what DCC acts on (the
# readback moves within 75 ms of it in 397 of 418 groups) and, from idle
# outside the window below, it alone landed 277 of 277; the 10 two-step groups
# all had SZL's idle frame between our two frames. Frame 2 is kept only for the
# pre-tick class, where frame 1 went out <= MINUS5_PRETICK_S before SZL's tick
# and can be lost to it. 25 ms is mid-cycle on the 10 ms control grid. A stale
# or missing anchor falls back to two frames.
MINUS5_PRETICK_S = 0.025      # frame 1 this close to SZL's next tick keeps frame 2
MINUS5_ANCHOR_MAX_AGE_S = 3.0  # older anchor: predicted tick is not trusted
# Hard asks (route 547): at aTarget <= MINUS5_HARD_ASK the setpoint slews
# 2-3 km/h/s under the minus1 tap cap, about as fast as the car slows, so the
# gap freezes short of the law's target while the 10 km/h grid blocks minus5
# (its drop exceeds the error). Rule A lets minus5 land up to SETPOINT_DEADZONE
# past the current target there, provided the error left after pending is
# itself >= SETPOINT_DEADZONE (never in the idle slot after a tap), the landing
# clears the floor and stays within SETPOINT_BIAS_MAX + SETPOINT_DEADZONE of
# the car (the plant saturates near there). Restore only sends plus1 past
# SETPOINT_DEADZONE, so our own landing cannot trip it. Shallower asks keep
# the old guard. DESIGN.md: "Hard asks let minus5 land within the deadzone".
MINUS5_HARD_ASK = -0.8        # m/s² — at or below this the relaxed guard applies
MINUS1_YIELD_KMH = 1.0
# minus1 is a tap, never a hold: at most this many consecutive slots, then one
# idle slot releases the lever. Out of a hold of >= ~0.4 s DCC can reset a deep
# setpoint to vEgo (a snap-up: braking drops ~0.5 m/s² for ~0.85 s); shorter
# runs never did (0 of 248 deep-gap steps, routes 515-52c). Two slots is
# ~0.35-0.4 s, on the threshold. DESIGN.md: "minus1 is a tap, never a hold".
MINUS1_MAX_SLOTS = 1
PENDING_TIMEOUT = 0.5         # s — forget what was sent, or an unresponsive DCC silences us for good

# Driver-spin hold — DESIGN.md: "Driver-spin hold". Above its no-load speed
# (~210 deg/s at the actuator = ~143 deg/s at the column through the 17:25
# gears) the servo's voltage limit collapses its output: STEERING_STATUS
# reports ~0 Nm and the panda rejects any command more than 1 Nm above it
# (TorqueMotorLimited). One rejection resets the panda's rate base to zero, so
# every following frame above 0.25 Nm is rejected too, the servo soft-offs
# after 50 ms without a valid frame and selfdrived raises steerFaultTemporary
# (route 4f8 s0, 17 rejected frames while the driver unwound a turn at
# 160 deg/s). While the wheel spins along the command faster than the servo
# can follow, the command is held at or below what the servo reports; nothing
# is given up, the servo could not add torque at that speed anyway. Column
# deg/s; hysteresis against the SZL rate hovering at the threshold.
SPIN_HOLD_ON_DPS = 150.0
SPIN_HOLD_OFF_DPS = 100.0

# Servo re-arm after soft-off — DESIGN.md: "Servo re-arm after soft-off". The
# servo latches its soft-off (CONTROL_STATUS bit2) once it has missed the
# command stream and ignores TorqueControl until it receives an Off. Without
# a re-arm the only exit was the 10-frame steerFaultTemporary debounce
# dropping latActive, then SoftOff frames waiting for the servo's 2 Nm/s decay
# to reach zero before the Off: 990 ms of dead steering on route 4f7 s0,
# 110 ms per event on 4f7 s13. The logged Off -> bit-clear lag is under one
# frame; the holdoff only covers the status round trip and must stay below
# the 10-frame debounce so a latch an Off cannot clear still faults.
REARM_HOLDOFF_FRAMES = 5

# Servo torque ceiling — DESIGN.md: "Servo torque ceiling". The panda's
# TorqueMotorLimited check allows at most max(reported over its last 6
# STEERING_STATUS samples, 0) + max_torque_error (1 Nm, bmw.h) and the mirror
# below. Where the servo cannot follow — saturated at ~8.5 Nm in a tight slow
# turn (route 511 seg 1: command 9.6 Nm, reports 6.4-8.8) — the command ran
# past it, the panda rejected, the servo soft-offed and the re-arm reset it to
# 0: ~16 deg of wheel spring-back each time. The ceiling keeps the command one
# step inside the check: one sample fewer than the panda's window (so it lies
# inside whichever window the panda holds) and one wire quantum (0.125 Nm)
# under its margin. A servo that tracks the command never meets it.
SERVO_CEILING_SAMPLES = 5
SERVO_CEILING_MARGIN_NM = 0.875


def hold_offset_kmh(accel):
  """DCC_HOLD_OFFSET_KMH, faded out linearly as the braking ask deepens to
  -HOLD_OFFSET_FADE m/s² (0 at and beyond it). Added to the braking target."""
  return DCC_HOLD_OFFSET_KMH * max(0.0, 1.0 - abs(min(accel, 0.0)) / HOLD_OFFSET_FADE)


def accel_lift_target(v_target, v_current, accel, ask_age=0.0):
  """Accel-side setpoint target (m/s): the gap that delivers `accel`, its lift
  term faded in linearly up to ACCEL_LIFT_FADE, never below v_target. The fade
  holds for the first ACCEL_LIFT_FADE_HOLD s of a positive ask (`ask_age`, s),
  then ramps out over ACCEL_LIFT_FADE_RAMP s. Caller gates on accel > 0 and
  v_error > V_ERROR_DEADZONE."""
  fade = min(1.0, accel / ACCEL_LIFT_FADE)
  sustained = min(1.0, max(0.0, (ask_age - ACCEL_LIFT_FADE_HOLD) / ACCEL_LIFT_FADE_RAMP))
  lift_kmh = accel / K_DCC_UP * (fade + (1.0 - fade) * sustained)
  gap_kmh = min(lift_kmh + DCC_HOLD_OFFSET_KMH, ACCEL_BIAS_MAX)
  return max(v_target, v_current + gap_kmh * CV.KPH_TO_MS)


def minus5_landing_kmh(setpoint_kmh):
  """Where a minus5 will actually put the setpoint, in the same units as
  CS.out.cruiseState.speed (km/h).

  DCC snaps down to the next multiple of STEP5_GRID_KMH strictly below the
  current value. STEP5_GRID_PHASE places that grid in these units. Exact on 54
  of 54 measured landings.
  """
  raw = round(setpoint_kmh + STEP5_GRID_PHASE)
  land = STEP5_GRID_KMH * ((raw - 1) // STEP5_GRID_KMH)
  return land - STEP5_GRID_PHASE


class CarController(CarControllerBase):
  def __init__(self, dbc_name, CP):
    super().__init__(dbc_name, CP)
    self.flags = CP.flags
    # Lowest setpoint the law commands. openpilot never cancels DCC for low
    # speed; below this only the driver disengages (brake or stalk cancel).
    self.min_cruise_setpoint = CP.minEnableSpeed + CruiseSettings.MIN_SPEED_BUFFER * CV.KPH_TO_MS

    self.cruise_cancel = False
    self.cruise_enabled_prev = False
    self.apply_torque_last = 0
    # Driver-spin hold state (see SPIN_HOLD_ON_DPS); frames counted for tests/telemetry.
    self.spin_hold = False
    self.spin_hold_frames = 0
    # Servo re-arm state (see REARM_HOLDOFF_FRAMES); re-arms counted for tests/telemetry.
    self.rearm_holdoff = 0
    self.servo_rearms = 0
    # Servo torque ceiling (see SERVO_CEILING_SAMPLES): the latest reports, Nm.
    self.servo_reports = deque(maxlen=SERVO_CEILING_SAMPLES)
    self.last_cruise_rx_timestamp = 0
    self.last_cruise_tx_timestamp = 0
    self.rx_cruise_stalk_counter_last = -1
    self.tx_cruise_stalk_counter = -1
    # Burst counter-overwrite tracking: M slots, K frames, last cadence used.
    # DESIGN.md: "The counter machinery".
    self.cruise_burst_slots = 0
    self.cruise_burst_frames = 0
    self.cruise_burst_interval = SINGLE_INTERVAL
    self.cruise_in_lead_window_prev = False
    # Handoff latch: set once SZL has taken the counter back. Forces the next
    # command to start a fresh burst resynced from RX.
    self.cruise_burst_released = False
    self.cruise_release_rx_cnt = -1

    # Concordance state: vTarget history for its trend, and the braking latch.
    self.v_target_hist = deque(maxlen=int(round(DV_WINDOW / DT_CTRL)) + 1)
    self.setpoint_braking = False
    self.accel_ask_start_ns = None   # start of the current positive accel ask
    self.accel_ask_age = 0.0         # s, kept for logging and tests
    # True once this braking episode has sent a down command: narrows the gate
    # to SETPOINT_HOLD_DEADZONE until the episode ends.
    self.setpoint_commanding = False
    # Frames actually transmitted for the current slot's command, so minus5 can
    # be released after a counted number rather than a wall-clock window.
    self.slot_cmd_frames = 0
    self.slot_frame_budget = MINUS5_ASSERT_FRAMES   # minus5 frames this decision

    # Per-slot command selection: what was decided this slot, and how much
    # setpoint we have asked for but not yet seen arrive.
    self.slot_cmd = None
    self.slot_decided_ns = 0
    self.minus1_slots = 0        # consecutive slots decided as minus1
    self.setpoint_pending = 0.0
    self.setpoint_pending_ns = 0
    self.setpoint_last_seen = None

    # Debt ledger: the driver's set speed in km/h, latched while openpilot is
    # driving (v_cruise is not live otherwise). Every downward bias is borrowed
    # from it and repaid. Zero means nothing is owed. DESIGN.md: "The debt
    # ledger" (in "The command gate is a Schmitt trigger").
    self.setpoint_handback_kmh = 0.0
    self.setpoint_debt = 0.0     # derived each cycle, kept for logging and tests

    self.cruise_bus = CanBus.PT_CAN
    if CP.flags & BmwFlags.DYNAMIC_CRUISE_CONTROL:
      self.cruise_bus = CanBus.F_CAN

    self.packer = CANPacker(dbc_name[Bus.pt])

  def _spin_hold(self, apply_torque, CS):
    """Cap the rate-limited command at the servo's reported torque while the
    driver spins the wheel along it faster than SPIN_HOLD_ON_DPS.

    The drop is instant (the panda allows any decrease); the rise afterwards
    goes through the normal STEER_DELTA_UP limiter because apply_torque_last
    takes the held value. The hold only ever lowers: a report above the
    command leaves it alone, a report of the opposite sign (or none) holds at
    zero. steeringPressed is deliberately not required — on this car it means
    the voice button or the gas pedal, not a hand on the wheel, while a column
    rate above the servo's own no-load speed can only be the driver.
    """
    rate = CS.out.steeringRateDeg
    along = apply_torque * rate > 0
    threshold = SPIN_HOLD_OFF_DPS if self.spin_hold else SPIN_HOLD_ON_DPS
    self.spin_hold = along and abs(rate) > threshold
    if not self.spin_hold:
      return apply_torque
    self.spin_hold_frames += 1
    sign = 1.0 if apply_torque > 0 else -1.0
    ceiling = max(sign * CS.out.steeringTorqueEps, 0.0)
    return sign * min(abs(apply_torque), ceiling)

  def _servo_ceiling(self, apply_torque):
    """Keep the command within SERVO_CEILING_MARGIN_NM of the servo's recent
    reports, on the panda's terms: the band is measured from zero when the
    reports sit on the other side, and only ever lowers the command."""
    if not self.servo_reports:
      return apply_torque
    if apply_torque >= 0:
      return min(apply_torque, max(max(self.servo_reports), 0.0) + SERVO_CEILING_MARGIN_NM)
    return max(apply_torque, min(min(self.servo_reports), 0.0) - SERVO_CEILING_MARGIN_NM)

  def _servo_rearm(self, CS):
    """True on the one frame an Off is sent to clear the servo's soft-off latch
    while lateral is active.

    Mode 0 carries zero torque and the panda never checks it. The torque ramp
    restarts from zero: the panda's rate base is zero after the violation that
    starved the servo, so anything above max_rate_up (0.25 Nm) would be
    rejected again and the servo starved again. For REARM_HOLDOFF_FRAMES after
    the Off the bit is not re-read (the status lags the Off by up to a frame);
    if it is still set after that, another Off goes out, and the carstate
    debounce (10 frames) faults as before if the latch never clears.
    """
    if self.rearm_holdoff > 0:
      self.rearm_holdoff -= 1
      return False
    if not CS.servo_soft_off:
      return False
    self.rearm_holdoff = REARM_HOLDOFF_FRAMES
    self.servo_rearms += 1
    self.apply_torque_last = 0
    self.spin_hold = False
    return True

  def update(self, CC, CS, now_nanos):

    # carstate withholds speed-stalk events for a press that re-engages DCC
    # while openpilot is already enabled (LKA); it needs openpilot's state.
    CS.op_enabled = bool(CC.enabled)

    actuators = CC.actuators
    can_sends = []

    v_target = actuators.speed

    v_current = CS.out.vEgo
    v_error = v_target - v_current

    accel = actuators.accel

    # Age of the positive ask (accel_lift_target's fade hold). Restarts on any
    # non-positive ask, a gas press or disengagement.
    if CC.enabled and accel > 0 and not CS.out.gasPressed:
      if self.accel_ask_start_ns is None:
        self.accel_ask_start_ns = now_nanos
      self.accel_ask_age = (now_nanos - self.accel_ask_start_ns) / 1e9
    else:
      self.accel_ask_start_ns = None
      self.accel_ask_age = 0.0

    # Anchor SZL's idle phase on an RX counter advance our own TX can't explain.
    if CS.cruise_stalk_counter != self.rx_cruise_stalk_counter_last:
      if (now_nanos - self.last_cruise_tx_timestamp) > 2 * DT_CTRL * 1e9:
        self.last_cruise_rx_timestamp = now_nanos
    self.rx_cruise_stalk_counter_last = CS.cruise_stalk_counter

    tx_this_cycle = False

    def cruise_cmd(cmd, interval):
      nonlocal tx_this_cycle
      if self.last_cruise_rx_timestamp == 0:
        return False

      # Position in SZL's 200 ms slot; modulo covers an anchor not refreshed.
      slot_period_ns = CRUISE_STALK_IDLE_TICK_STOCK * 1e9
      elapsed_in_slot_ns = (now_nanos - self.last_cruise_rx_timestamp) % slot_period_ns
      in_lead_window = elapsed_in_slot_ns >= slot_period_ns - PRE_TICK_LEAD * 1e9

      # Track the lead-window edge BEFORE any early return so M stays correct.
      crossing_into_lead = in_lead_window and not self.cruise_in_lead_window_prev
      self.cruise_in_lead_window_prev = in_lead_window

      # In the lead window, always send: ours lands first and SZL's idle frame
      # is suppressed by timing. Outside it, throttle to the cadence.
      dt_tx = (now_nanos - self.last_cruise_tx_timestamp) / 1e9
      if in_lead_window:
        if dt_tx < DT_CTRL / 2:
          return False
      elif dt_tx < interval - DT_CTRL / 2:
        return False

      # Resync from RX on burst start, else carry our own +1 sequence. A burst
      # ends on BURST_LIVE_WINDOW of silence or, in practice, the handoff latch.
      burst_dead = self.tx_cruise_stalk_counter < 0 or dt_tx > BURST_LIVE_WINDOW \
                   or self.cruise_burst_released
      if burst_dead:
        self.tx_cruise_stalk_counter = self.rx_cruise_stalk_counter_last
        self.cruise_burst_slots = 0
        self.cruise_burst_frames = 0
        self.cruise_burst_released = False
        self.cruise_release_rx_cnt = -1
      self.tx_cruise_stalk_counter = (self.tx_cruise_stalk_counter + 1) % 15
      self.cruise_burst_frames += 1
      # One overwritten slot per lead-window entry edge.
      if crossing_into_lead:
        self.cruise_burst_slots += 1
      # Track cadence for trailing-frame replication after commanding ends.
      if cmd is not None:
        self.cruise_burst_interval = interval
      can_sends.append(bmwcan.create_accel_command(self.packer, cmd, self.cruise_bus, self.tx_cruise_stalk_counter))
      self.last_cruise_tx_timestamp = now_nanos
      tx_this_cycle = True
      # A slot's command released on the wire is never resumed in that slot:
      # DCC reads the late frame as a new press. Only once it has had a frame
      # out -- idle frames ahead of its first one (trailing overwrite at HOLD
      # cadence) must not cancel it. slot_decided_ns is kept, so the next
      # decision waits for the slot to end.
      if cmd is not self.slot_cmd and self.slot_cmd_frames > 0:
        self.slot_cmd = None
      return True

    def cruise_burst_release_safe():
      # Legacy (1 + M − K) mod 15 ∈ [1, 7] test. Its rationale was retracted
      # 2026-09-06 but the trailing behaviour it gates is field-proven — see
      # DESIGN.md: "How DCC accepts 0x194" before changing it.
      if self.cruise_burst_slots < 1:
        return False
      delta = (1 + self.cruise_burst_slots - self.cruise_burst_frames) % 15
      return 1 <= delta <= 7

    if not CC.enabled and self.cruise_enabled_prev:
      self.cruise_cancel = True
    if not CS.out.cruiseState.enabled:
      self.cruise_cancel = False

    # Concordance gate — DESIGN.md: "Concordance gate — two estimates must agree".
    self.v_target_hist.append(v_target)
    if len(self.v_target_hist) == self.v_target_hist.maxlen:
      dv_target = v_target - self.v_target_hist[0]
    else:
      # No full window yet means no second estimate: hold (never fall back to
      # accel alone — that is route 454's bare sign test).
      dv_target = 0.0
    if not CC.enabled:
      self.setpoint_braking = False
      self.v_target_hist.clear()
    elif accel < 0 and (dv_target < 0
                        or v_target < v_current - BRAKE_LATCH_BELOW_KMH * CV.KPH_TO_MS):
      self.setpoint_braking = True
    elif accel > 0 and dv_target > 0:
      self.setpoint_braking = False
    if not self.setpoint_braking:
      self.setpoint_commanding = False
    # else: the two estimates disagree — hold the state we are already in.

    # A changed reading is a fresh 0x193 report: nothing is in flight any more.
    if CS.out.cruiseState.speed != self.setpoint_last_seen:
      self.setpoint_last_seen = CS.out.cruiseState.speed
      self.setpoint_pending = 0.0
    elif (now_nanos - self.setpoint_pending_ns) / 1e9 > PENDING_TIMEOUT:
      self.setpoint_pending = 0.0
    if not self.setpoint_braking:
      self.setpoint_pending = 0.0
      self.slot_cmd = None
      self.minus1_slots = 0

    cruise_stalk_human_pressing = CS.cruise_stalk_resume or CS.cruise_stalk_cancel or CS.cruise_stalk_speed != 0

    # Latch the hand-back point while we still have the car (range-checked
    # like register.py's cruise-ceiling memory).
    if CC.enabled and CS.out.cruiseState.enabled and 30.0 <= CS.out.vCruise <= 145.0:
      self.setpoint_handback_kmh = CS.out.vCruise

    # Drop the claim when the driver takes the stalk (their value stands) or
    # DCC loses availability (the setpoint memory goes with it).
    if cruise_stalk_human_pressing or not CS.out.cruiseState.available:
      self.setpoint_handback_kmh = 0.0

    # Debt is measured off the setpoint readback, never counted from frames.
    self.setpoint_debt = 0.0
    if self.setpoint_handback_kmh > 0.0:
      self.setpoint_debt = min(SETPOINT_BIAS_MAX,
                               self.setpoint_handback_kmh - CS.out.cruiseState.speed * 3.6)

    if not cruise_stalk_human_pressing and CS.out.cruiseState.enabled:
      if self.cruise_cancel:
        cruise_cmd(CruiseStalk.cancel, SINGLE_INTERVAL)
      elif CC.enabled:
        if CS.out.gasPressed:
          # Intended: the driver speeds the car up to override openpilot's
          # setpoint. plus1 goes out continuously while the pedal is down
          # (1 km/h per 200 ms slot) and the setpoint law below is bypassed.
          cruise_cmd(CruiseStalk.plus1, SINGLE_INTERVAL)
        else:
          # Setpoint target: v_target (planner vTarget ~0.5 s ahead, not the
          # driver's set speed), deepened by the plant-inverting bias during a
          # braking episode and lifted to the gap that delivers aTarget while
          # accelerating — DESIGN.md: "The setpoint is a torque request, not a
          # speed" and "The accel side inverts the plant".
          sp_target = v_target
          if not self.setpoint_braking and accel > 0 and v_error > V_ERROR_DEADZONE:
            # The gap that delivers aTarget, or vTarget if that is further:
            # never cap the destination at the ask (route 45c). Only while
            # vTarget is ahead of the car, or the restore branch below would
            # chase the gap past the vTarget guard.
            # Lift faded in for small, fresh asks (accel_lift_target).
            sp_target = accel_lift_target(v_target, v_current, accel, self.accel_ask_age)
          if self.setpoint_braking:
            # min(accel, 0): a positive blip holds the bias; the latch releases.
            bias = max(min(accel, 0.0) / K_DCC, -SETPOINT_BIAS_MAX) * CV.KPH_TO_MS
            sp_target = (min(v_target, v_current + bias)
                         + hold_offset_kmh(accel) * CV.KPH_TO_MS)

          setpoint_error = sp_target - CS.out.cruiseState.speed
          active_deadzone_kmh = (SETPOINT_HOLD_DEADZONE if self.setpoint_commanding
                                 else SETPOINT_DEADZONE)
          active_deadzone = active_deadzone_kmh * CV.KPH_TO_MS
          setpoint_deadzone = SETPOINT_DEADZONE * CV.KPH_TO_MS

          # No v_error term on the decel side — the setpoint deadzone replaces it.
          decel_gate = self.setpoint_braking and setpoint_error < -active_deadzone

          if v_error > V_ERROR_DEADZONE and accel > 0 and setpoint_error > 0:
            interval = HOLD_INTERVAL if accel >= ACCEL_HOLD_THRESHOLD else SINGLE_INTERVAL
            cruise_cmd(CruiseStalk.plus1, interval)

          elif accel < 0 and decel_gate and CS.out.cruiseState.speed > self.min_cruise_setpoint:
            headroom_kmh = (CS.out.cruiseState.speed - self.min_cruise_setpoint) * 3.6
            # One decision per SZL slot, held for the slot.
            if (now_nanos - self.slot_decided_ns) / 1e9 >= CRUISE_STALK_IDLE_TICK_STOCK:
              self.slot_decided_ns = now_nanos
              self.slot_cmd_frames = 0
              self.slot_frame_budget = MINUS5_ASSERT_FRAMES
              err_kmh = -setpoint_error * 3.6 - self.setpoint_pending
              # minus5's landing, from the setpoint expected once pending lands.
              sp_eff_kmh = CS.out.cruiseState.speed * 3.6 - self.setpoint_pending
              m5_land_kmh = minus5_landing_kmh(sp_eff_kmh)
              m5_drop_kmh = sp_eff_kmh - m5_land_kmh
              # The whole overshoot guard: minus5 only if it lands at or above
              # the target (and the floor).
              m5_floor_ok = m5_land_kmh >= self.min_cruise_setpoint * 3.6
              # Rule A: on a hard ask the landing may sit up to the deadzone
              # past the target (and within the depth cap of the car).
              m5_hard_ask = (accel <= MINUS5_HARD_ASK
                             and err_kmh >= SETPOINT_DEADZONE
                             and STEP5_MIN_USEFUL_KMH <= m5_drop_kmh <= err_kmh + SETPOINT_DEADZONE
                             and m5_land_kmh >= v_current * 3.6 - (SETPOINT_BIAS_MAX + SETPOINT_DEADZONE))
              if m5_floor_ok and (STEP5_MIN_USEFUL_KMH <= m5_drop_kmh <= err_kmh
                                  or m5_hard_ask):
                self.slot_cmd = CruiseStalk.minus5
                self.setpoint_pending += m5_drop_kmh
                self.setpoint_pending_ns = now_nanos
                self.setpoint_commanding = True
              elif (err_kmh >= active_deadzone_kmh and headroom_kmh >= 1
                    and self.minus1_slots < MINUS1_MAX_SLOTS):
                self.slot_cmd = CruiseStalk.minus1
                self.setpoint_pending += MINUS1_YIELD_KMH
                self.setpoint_pending_ns = now_nanos
                self.setpoint_commanding = True
              else:
                # Includes the forced idle slot after a minus1 tap.
                self.slot_cmd = None
              self.minus1_slots = (self.minus1_slots + 1
                                   if self.slot_cmd is CruiseStalk.minus1 else 0)
            if self.slot_cmd is not None:
              # minus5 releases after its frame budget; minus1 holds its one slot.
              if (self.slot_cmd is not CruiseStalk.minus5
                  or self.slot_cmd_frames < self.slot_frame_budget):
                if cruise_cmd(self.slot_cmd, SINGLE_INTERVAL):
                  self.slot_cmd_frames += 1
                  if self.slot_cmd is CruiseStalk.minus5 and self.slot_cmd_frames == 1:
                    # Frame 1 is out: frame 2 only if it went just before
                    # SZL's tick (it may be lost) or the anchor is not trusted.
                    slot_period_ns = CRUISE_STALK_IDLE_TICK_STOCK * 1e9
                    to_tick_s = (slot_period_ns - (now_nanos - self.last_cruise_rx_timestamp)
                                 % slot_period_ns) / 1e9
                    anchor_age_s = (now_nanos - self.last_cruise_rx_timestamp) / 1e9
                    pre_tick = to_tick_s <= MINUS5_PRETICK_S
                    stale = self.last_cruise_rx_timestamp == 0 or anchor_age_s > MINUS5_ANCHOR_MAX_AGE_S
                    self.slot_frame_budget = MINUS5_ASSERT_FRAMES if (pre_tick or stale) else 1

          # Restore: walk a parked setpoint back up with plus1 at SINGLE
          # (<= 0.19 m/s²; plus5 would lurch). DESIGN.md: "The setpoint is a
          # torque request, not a speed" (Restore).
          elif setpoint_error > setpoint_deadzone:
            cruise_cmd(CruiseStalk.plus1, SINGLE_INTERVAL)

      # Repay the debt while openpilot is not driving — in practice on the DCC
      # rising edge after a disengage/brake standby. Threshold is one step, not
      # the deadzone. DESIGN.md: "The debt ledger".
      elif self.setpoint_debt >= MINUS1_YIELD_KMH:
        cruise_cmd(CruiseStalk.plus1, SINGLE_INTERVAL)

    # Trailing overwrite: neutral act=0 frames until release is safe; yields
    # to the driver. DESIGN.md: "The counter machinery".
    burst_alive = self.tx_cruise_stalk_counter >= 0 \
                  and (now_nanos - self.last_cruise_tx_timestamp) / 1e9 < BURST_LIVE_WINDOW
    if burst_alive and not cruise_stalk_human_pressing and not cruise_burst_release_safe():
      cruise_cmd(None, self.cruise_burst_interval)

    # Handoff latch: arm on the first silent cycle, fire once SZL's counter
    # moves while we are still silent, so a resume resyncs instead of breaking
    # +1 (route 444). DESIGN.md: "The counter machinery".
    if tx_this_cycle:
      self.cruise_release_rx_cnt = -1
    elif self.tx_cruise_stalk_counter >= 0 and (cruise_stalk_human_pressing or cruise_burst_release_safe()):
      if self.cruise_release_rx_cnt < 0:
        self.cruise_release_rx_cnt = self.rx_cruise_stalk_counter_last
      elif self.rx_cruise_stalk_counter_last != self.cruise_release_rx_cnt:
        self.cruise_burst_released = True

    if self.flags & BmwFlags.STEPPER_SERVO_CAN:
      self.servo_reports.append(float(CS.out.steeringTorqueEps))
      if CC.enabled and CC.latActive:
        if self._servo_rearm(CS):
          can_sends.append(bmwcan.create_steer_command(self.frame, SteeringModes.Off))
        else:
          new_steer = actuators.torque * CarControllerParams.STEER_MAX
          apply_torque = apply_dist_to_meas_limits(new_steer, self.apply_torque_last, CS.out.steeringTorqueEps,
                                             CarControllerParams.STEER_DELTA_UP, CarControllerParams.STEER_DELTA_DOWN,
                                             CarControllerParams.STEER_ERROR_MAX, CarControllerParams.STEER_MAX)
          apply_torque = self._spin_hold(apply_torque, CS)
          apply_torque = self._servo_ceiling(apply_torque)
          self.apply_torque_last = apply_torque
          can_sends.append(bmwcan.create_steer_command(self.frame, SteeringModes.TorqueControl, apply_torque))
      elif not CS.cruise_stalk_cancel and not CS.out.brakePressed and not CS.out.gasPressed and self.apply_torque_last != 0:
        self.spin_hold = False
        self.rearm_holdoff = 0
        can_sends.append(bmwcan.create_steer_command(self.frame, SteeringModes.SoftOff, self.apply_torque_last))
        self.apply_torque_last = CS.out.steeringTorqueEps
      else:
        self.spin_hold = False
        self.rearm_holdoff = 0
        self.apply_torque_last = 0
        can_sends.append(bmwcan.create_steer_command(self.frame, SteeringModes.Off))

    self.cruise_enabled_prev = CC.enabled

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / CarControllerParams.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    new_actuators.speed = v_target

    self.frame += 1
    return new_actuators, can_sends
