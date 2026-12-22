from collections import deque

from opendbc.car import Bus, DT_CTRL
from opendbc.car.lateral import apply_dist_to_meas_limits
from bmw import bmwcan
from bmw.bmwcan import SteeringModes, CruiseStalk
from bmw.values import CarControllerParams, CanBus, BmwFlags, CruiseSettings
from opendbc.car.interfaces import CarControllerBase
from opendbc.can import CANPacker
from opendbc.car.common.conversions import Conversions as CV


# DCC cruise-stalk control. Rationale, measurements and route evidence for every
# constant are in ../DESIGN.md; sections are cited as DESIGN.md: "<heading>".

# 0x194 counter machinery — DESIGN.md: "How DCC accepts 0x194" and "The counter
# machinery". Field-proven; do not tune without on-car verification. Our frame
# suppresses SZL's by TIMING, and the surviving stream must step exactly +1.
CRUISE_STALK_IDLE_TICK_STOCK = 0.2  # s — SZL's open-loop 5 Hz idle slot
HOLD_INTERVAL = 0.025         # nominal 40 Hz, measures 48 Hz on the 10 ms grid
SINGLE_INTERVAL = 0.050       # 20 Hz
PRE_TICK_LEAD = 0.015         # s — overwrite window before SZL's tick, >= 1 control cycle with jitter
BURST_LIVE_WINDOW = 0.5       # s — burst considered live until this long without TX

# Accel side — DESIGN.md: "DCC cruise-stalk control" and "The accel side inverts the plant"
V_ERROR_DEADZONE = 0.5 / 3.6   # m/s — accel-side entry gate
ACCEL_HOLD_THRESHOLD = 0.3     # m/s² — HOLD above, SINGLE below
K_DCC_UP = 0.107               # m/s² per km/h of setpoint gap (measured, not shaded)
DCC_HOLD_OFFSET_KMH = 1.17     # readback above vEgo at zero accel
ACCEL_BIAS_MAX = 12.0          # km/h above vEgo, same bound as the decel side
# Small-ask lift fade — DESIGN.md: "Small-ask lift fade".
ACCEL_LIFT_FADE = 0.3          # m/s² — ask at which the lift is fully in
ACCEL_LIFT_FADE_HOLD = 2.0     # s — fresh-ask window that keeps the fade
ACCEL_LIFT_FADE_RAMP = 1.0     # s — then the full lift is back in

# Decel side — DESIGN.md: "The setpoint is a torque request, not a speed". K_DCC is
# deliberately stiffer than the measured 0.0935, so every ask lands shallow of the plant.
K_DCC = 0.12                   # m/s² of DCC response per km/h of setpoint gap
SETPOINT_BIAS_MAX = 12.0       # km/h below vEgo — plant floor −1.12 m/s²
# DCC_HOLD_OFFSET_KMH is added to small braking asks and fades out by this ask; same
# section, "Hold offset for small asks".
HOLD_OFFSET_FADE = 0.3         # m/s² — ask at which the offset is gone

# Command gate — DESIGN.md: "The command gate is a Schmitt trigger". The full deadzone
# opens a braking episode, the narrow one keeps it open; restore always pays the full width.
SETPOINT_DEADZONE = 3.0        # km/h — how far off target before we command
SETPOINT_HOLD_DEADZONE = 1.0   # km/h — once an episode is under way

# Concordance gate — DESIGN.md: "Concordance gate — two estimates must agree". Only the
# SIGN of the vTarget delta is read; DV_WINDOW is the deque length, not a tuning knob.
DV_WINDOW = 0.30               # s — 6 modelV2 frames at 20 Hz
BRAKE_LATCH_BELOW_KMH = 1.0    # km/h — vTarget this far under vEgo also counts as agreeing to brake

# Command selection — DESIGN.md: "Command selection — one decision per SZL slot",
# "±1 is a step; ±5 snaps to a grid" and "±5 needs no threshold". plus5 is never sent.
STEP5_GRID_KMH = 10.0         # DCC snaps to this grid on minus5 (and plus5)
STEP5_MIN_USEFUL_KMH = 2.0    # below this it is the ±1 command's job anyway
# Grid position in cruiseState.speed units (speed ≡ 8 mod 10). NOT the cosmetic
# CruiseSettings.CLUSTER_OFFSET, although both are 2; a test pins them apart.
STEP5_GRID_PHASE = 2.0        # km/h
# minus5 frame budget, counted in frames, not seconds: held longer, DCC auto-repeats into
# a second grid step — DESIGN.md: "minus5 is released after frame 1 unless it went out just before SZL's tick".
MINUS5_ASSERT_FRAMES = 2      # frame budget when frame 2 may be needed, then release
MINUS5_PRETICK_S = 0.025      # frame 1 this close to SZL's next tick keeps frame 2
MINUS5_ANCHOR_MAX_AGE_S = 3.0  # older anchor: predicted tick is not trusted
# Hard asks: minus5 may land up to SETPOINT_DEADZONE past the target —
# DESIGN.md: "Hard asks let minus5 land within the deadzone".
MINUS5_HARD_ASK = -0.8        # m/s² — at or below this the relaxed guard applies
MINUS1_YIELD_KMH = 1.0        # km/h one minus1 tap moves the setpoint
# minus1 is a tap: this many slots, then one idle slot. A hold of >= ~0.4 s can make DCC
# reset a deep setpoint to vEgo — DESIGN.md: "minus1 is a tap, never a hold".
MINUS1_MAX_SLOTS = 1
PENDING_TIMEOUT = 0.5         # s — forget what was sent, or an unresponsive DCC silences us for good

# Driver-spin hold — DESIGN.md: "Driver-spin hold". Column deg/s, with hysteresis. Above
# the servo's no-load speed (~143 deg/s) its report collapses and the panda would reject.
SPIN_HOLD_ON_DPS = 150.0
SPIN_HOLD_OFF_DPS = 100.0

# Servo re-arm — DESIGN.md: "Servo re-arm after soft-off". Must stay below the 10-frame
# steerFaultTemporary debounce, so a latch an Off cannot clear still faults.
REARM_HOLDOFF_FRAMES = 5

# Servo torque ceiling — DESIGN.md: "Servo torque ceiling". One sample fewer than the
# panda's 6-sample window and one wire quantum (0.125 Nm) under its 1 Nm max_torque_error
# (bmw.h): keep both inside the panda's check.
SERVO_CEILING_SAMPLES = 5
SERVO_CEILING_MARGIN_NM = 0.875


def hold_offset_kmh(accel):
  """DCC_HOLD_OFFSET_KMH, faded out linearly as the braking ask deepens to
  -HOLD_OFFSET_FADE m/s² (0 at and beyond it). Added to the braking target."""
  return DCC_HOLD_OFFSET_KMH * max(0.0, 1.0 - abs(min(accel, 0.0)) / HOLD_OFFSET_FADE)


def accel_lift_target(v_target, v_current, accel, ask_age=0.0):
  """Accel-side setpoint target (m/s): the gap that delivers `accel`, never below
  v_target. The lift is faded for small asks until `ask_age` (s) is past the hold.
  Caller gates on accel > 0 and v_error > V_ERROR_DEADZONE."""
  fade = min(1.0, accel / ACCEL_LIFT_FADE)
  sustained = min(1.0, max(0.0, (ask_age - ACCEL_LIFT_FADE_HOLD) / ACCEL_LIFT_FADE_RAMP))
  lift_kmh = accel / K_DCC_UP * (fade + (1.0 - fade) * sustained)
  gap_kmh = min(lift_kmh + DCC_HOLD_OFFSET_KMH, ACCEL_BIAS_MAX)
  return max(v_target, v_current + gap_kmh * CV.KPH_TO_MS)


def minus5_landing_kmh(setpoint_kmh):
  """Where a minus5 puts the setpoint (km/h, cruiseState.speed units): the next
  grid multiple strictly below it. DESIGN.md: "±1 is a step; ±5 snaps to a grid"."""
  raw = round(setpoint_kmh + STEP5_GRID_PHASE)
  land = STEP5_GRID_KMH * ((raw - 1) // STEP5_GRID_KMH)
  return land - STEP5_GRID_PHASE


class CarController(CarControllerBase):
  def __init__(self, dbc_name, CP):
    super().__init__(dbc_name, CP)
    self.flags = CP.flags
    # Lowest setpoint the law commands; openpilot never cancels DCC for low speed.
    self.min_cruise_setpoint = CP.minEnableSpeed + CruiseSettings.MIN_SPEED_BUFFER * CV.KPH_TO_MS

    self.cruise_cancel = False
    self.cruise_enabled_prev = False
    self.apply_torque_last = 0
    # Driver-spin hold (SPIN_HOLD_ON_DPS); frames counted for tests/telemetry.
    self.spin_hold = False
    self.spin_hold_frames = 0
    # Servo re-arm (REARM_HOLDOFF_FRAMES); re-arms counted for tests/telemetry.
    self.rearm_holdoff = 0
    self.servo_rearms = 0
    # Latest servo torque reports, Nm (SERVO_CEILING_SAMPLES).
    self.servo_reports = deque(maxlen=SERVO_CEILING_SAMPLES)
    self.last_cruise_rx_timestamp = 0
    self.last_cruise_tx_timestamp = 0
    self.rx_cruise_stalk_counter_last = -1
    self.tx_cruise_stalk_counter = -1
    # Burst tracking — DESIGN.md: "The counter machinery": M slots, K frames, last cadence.
    self.cruise_burst_slots = 0
    self.cruise_burst_frames = 0
    self.cruise_burst_interval = SINGLE_INTERVAL
    self.cruise_in_lead_window_prev = False
    # Handoff latch: SZL has taken the counter back; the next command resyncs from RX.
    self.cruise_burst_released = False
    self.cruise_release_rx_cnt = -1

    # Concordance state: vTarget history for its trend, and the braking latch.
    self.v_target_hist = deque(maxlen=int(round(DV_WINDOW / DT_CTRL)) + 1)
    self.setpoint_braking = False
    self.accel_ask_start_ns = None   # start of the current positive accel ask
    self.accel_ask_age = 0.0         # s, kept for logging and tests
    # This braking episode has sent a down command: the gate uses SETPOINT_HOLD_DEADZONE.
    self.setpoint_commanding = False
    # Frames transmitted for the current slot's command.
    self.slot_cmd_frames = 0
    self.slot_frame_budget = MINUS5_ASSERT_FRAMES   # minus5 frames this decision

    # Per-slot command selection, and the setpoint change asked for but not yet seen.
    self.slot_cmd = None
    self.slot_decided_ns = 0
    self.minus1_slots = 0        # consecutive slots decided as minus1
    self.setpoint_pending = 0.0
    self.setpoint_pending_ns = 0
    self.setpoint_last_seen = None

    # Debt ledger — DESIGN.md: "The debt ledger". The driver's set speed (km/h), latched
    # while openpilot drives; zero means nothing is owed.
    self.setpoint_handback_kmh = 0.0
    self.setpoint_debt = 0.0     # derived each cycle, kept for logging and tests

    self.cruise_bus = CanBus.PT_CAN
    if CP.flags & BmwFlags.DYNAMIC_CRUISE_CONTROL:
      self.cruise_bus = CanBus.F_CAN

    self.packer = CANPacker(dbc_name[Bus.pt])

  def _spin_hold(self, apply_torque, CS):
    """Cap the command at the servo's reported torque while the driver spins the wheel
    along it faster than the servo can follow. Only ever lowers. steeringPressed is not
    used: on this car it is the voice button or the gas. DESIGN.md: "Driver-spin hold"."""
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
    """Keep the command within SERVO_CEILING_MARGIN_NM of the servo's recent reports, as
    the panda measures it. Only ever lowers. DESIGN.md: "Servo torque ceiling"."""
    if not self.servo_reports:
      return apply_torque
    if apply_torque >= 0:
      return min(apply_torque, max(max(self.servo_reports), 0.0) + SERVO_CEILING_MARGIN_NM)
    return max(apply_torque, min(min(self.servo_reports), 0.0) - SERVO_CEILING_MARGIN_NM)

  def _servo_rearm(self, CS):
    """True on the one frame an Off is sent to clear the servo's soft-off latch while
    lateral is active. The ramp must restart from zero: the panda's rate base is zero
    after a violation, so a higher command would be rejected and starve the servo again.
    DESIGN.md: "Servo re-arm after soft-off"."""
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

    # carstate needs it to withhold a stalk press that re-engages DCC in LKA.
    CS.op_enabled = bool(CC.enabled)

    actuators = CC.actuators
    can_sends = []

    v_target = actuators.speed

    v_current = CS.out.vEgo
    v_error = v_target - v_current

    accel = actuators.accel

    # Age of the positive ask (accel_lift_target); any non-positive ask, gas or disengage restarts it.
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

      # In the lead window always send, so ours lands ahead of SZL's idle frame.
      dt_tx = (now_nanos - self.last_cruise_tx_timestamp) / 1e9
      if in_lead_window:
        if dt_tx < DT_CTRL / 2:
          return False
      elif dt_tx < interval - DT_CTRL / 2:
        return False

      # Burst start: resync from RX. Within a burst: our own sequence, exactly +1 per frame.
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
      # Cadence for the trailing overwrite.
      if cmd is not None:
        self.cruise_burst_interval = interval
      can_sends.append(bmwcan.create_accel_command(self.packer, cmd, self.cruise_bus, self.tx_cruise_stalk_counter))
      self.last_cruise_tx_timestamp = now_nanos
      tx_this_cycle = True
      # A command released on the wire is never resumed in its slot (DCC reads a new
      # press), but only once it has had a frame out. slot_decided_ns is kept on purpose.
      if cmd is not self.slot_cmd and self.slot_cmd_frames > 0:
        self.slot_cmd = None
      return True

    def cruise_burst_release_safe():
      # Retracted rationale, field-proven behaviour: read DESIGN.md: "How DCC accepts
      # 0x194" before changing it.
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
      # No full window, no second estimate: hold. Never fall back to accel alone.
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

    # Latch the hand-back point while openpilot drives (range as in register.py).
    if CC.enabled and CS.out.cruiseState.enabled and 30.0 <= CS.out.vCruise <= 145.0:
      self.setpoint_handback_kmh = CS.out.vCruise

    # The driver took the stalk (their value stands), or DCC lost its setpoint memory.
    if cruise_stalk_human_pressing or not CS.out.cruiseState.available:
      self.setpoint_handback_kmh = 0.0

    # Measured off the setpoint readback, never counted from frames.
    self.setpoint_debt = 0.0
    if self.setpoint_handback_kmh > 0.0:
      self.setpoint_debt = min(SETPOINT_BIAS_MAX,
                               self.setpoint_handback_kmh - CS.out.cruiseState.speed * 3.6)

    if not cruise_stalk_human_pressing and CS.out.cruiseState.enabled:
      if self.cruise_cancel:
        cruise_cmd(CruiseStalk.cancel, SINGLE_INTERVAL)
      elif CC.enabled:
        if CS.out.gasPressed:
          # Intended: the driver's gas raises the setpoint and bypasses the law below.
          cruise_cmd(CruiseStalk.plus1, SINGLE_INTERVAL)
        else:
          # v_target is the planner's vTarget 0.75 s ahead, not the driver's set speed.
          # DESIGN.md: "The setpoint is a torque request, not a speed".
          sp_target = v_target
          if not self.setpoint_braking and accel > 0 and v_error > V_ERROR_DEADZONE:
            # Never cap the destination at the ask (route 45c), and lift only while vTarget
            # is ahead of the car, or restore would chase the gap past the vTarget guard.
            sp_target = accel_lift_target(v_target, v_current, accel, self.accel_ask_age)
          if self.setpoint_braking:
            # min(accel, 0): a positive blip holds the bias; the latch releases it.
            bias = max(min(accel, 0.0) / K_DCC, -SETPOINT_BIAS_MAX) * CV.KPH_TO_MS
            sp_target = (min(v_target, v_current + bias)
                         + hold_offset_kmh(accel) * CV.KPH_TO_MS)

          setpoint_error = sp_target - CS.out.cruiseState.speed
          active_deadzone_kmh = (SETPOINT_HOLD_DEADZONE if self.setpoint_commanding
                                 else SETPOINT_DEADZONE)
          active_deadzone = active_deadzone_kmh * CV.KPH_TO_MS
          setpoint_deadzone = SETPOINT_DEADZONE * CV.KPH_TO_MS

          # No v_error term here on purpose: the setpoint deadzone replaces it.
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
              # Overshoot guard: minus5 only if it lands at or above the target and the floor ...
              m5_floor_ok = m5_land_kmh >= self.min_cruise_setpoint * 3.6
              # ... except rule A: on a hard ask up to the deadzone past the target.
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
                    # Frame 2 only if frame 1 may be lost to SZL's tick, or the anchor is stale.
                    slot_period_ns = CRUISE_STALK_IDLE_TICK_STOCK * 1e9
                    to_tick_s = (slot_period_ns - (now_nanos - self.last_cruise_rx_timestamp)
                                 % slot_period_ns) / 1e9
                    anchor_age_s = (now_nanos - self.last_cruise_rx_timestamp) / 1e9
                    pre_tick = to_tick_s <= MINUS5_PRETICK_S
                    stale = self.last_cruise_rx_timestamp == 0 or anchor_age_s > MINUS5_ANCHOR_MAX_AGE_S
                    self.slot_frame_budget = MINUS5_ASSERT_FRAMES if (pre_tick or stale) else 1

          # Restore with plus1 at SINGLE (plus5 would lurch).
          elif setpoint_error > setpoint_deadzone:
            cruise_cmd(CruiseStalk.plus1, SINGLE_INTERVAL)

      # Repay the debt while openpilot is not driving. The threshold is one step, not the
      # deadzone — DESIGN.md: "The debt ledger".
      elif self.setpoint_debt >= MINUS1_YIELD_KMH:
        cruise_cmd(CruiseStalk.plus1, SINGLE_INTERVAL)

    # Trailing overwrite: neutral frames until release is safe; yields to the driver.
    # DESIGN.md: "The counter machinery".
    burst_alive = self.tx_cruise_stalk_counter >= 0 \
                  and (now_nanos - self.last_cruise_tx_timestamp) / 1e9 < BURST_LIVE_WINDOW
    if burst_alive and not cruise_stalk_human_pressing and not cruise_burst_release_safe():
      cruise_cmd(None, self.cruise_burst_interval)

    # Handoff latch: arm on the first silent cycle, fire once SZL's counter moves while we
    # are silent, so a resume resyncs instead of breaking +1.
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
