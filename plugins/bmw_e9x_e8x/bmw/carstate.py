import os
import time

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs, create_button_events
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from bmw.values import DBC, CanBus, BmwFlags, CruiseSettings
from bmw.fuel import FuelMeter, read_ul_per_count

ButtonType = structs.CarState.ButtonEvent.Type

# Resume button hold duration thresholds (in frames at 100Hz = 10ms per frame)
# Long press threshold: 500ms (49 frames) — triggers gap adjust / personality cycle
RESUME_LONG_PRESS_FRAMES = 49


_sl_pub = None


def toggle_speed_limit_confirm():
  """Switch speedlimitd between its default and manual mode, via the plugin bus."""
  global _sl_pub
  try:
    if _sl_pub is None:
      from openpilot.selfdrive.plugins.plugin_bus import PluginPub
      _sl_pub = PluginPub('speedlimit_cmd_car')
    _sl_pub.send({'action': 'toggle_confirm'})
  except Exception:
    pass


def should_button_enable(buttonEvents, *, dcc_engaged, dcc_engaged_prev,
                        v_ego, min_enable_speed, lka_available):
  """Should openpilot engage this frame?  (CarStateBase.update_button_enable)

  Two sources, because this car has two engagement regimes:

  1. DCC rising edge — the normal path. Despite the base method's name this
     never looked at buttonEvents: openpilot follows DCC in, so ANY gesture
     that brings DCC up (plus, minus, and resume) engages openpilot.

  2. The stalk itself, but only below minEnableSpeed. DCC cannot engage under
     30 km/h, so source 1 never fires down there and openpilot could not
     engage at all — no LKA, at any speed the driver would actually want it
     for. The release edge of accelCruise/decelCruise is the engage gesture,
     matching the panda's stalk latch (bmw.h, mask 0x0F). resume is excluded
     on both sides (user ruling 2026-08-20): it is not an engage gesture here
     and is already overloaded three ways (long press = gapAdjustCruise, short
     press while DCC engaged = speedlimitd mode switch, short press otherwise =
     resumeCruise).

  Source 2 is gated on v_ego AND on DCC being off, so a setpoint adjustment
  never reads as an engage request, and on lka_available: without a stepper
  servo there is no LKA to engage into (lka_mode.py). Kept as a free function so it is testable
  without constructing a CarState (CarStateBase is mocked in the plugin suite).
  """
  if dcc_engaged and not dcc_engaged_prev:
    return True

  if lka_available and not dcc_engaged and v_ego < min_enable_speed:
    for b in buttonEvents:
      if b.type in (ButtonType.accelCruise, ButtonType.decelCruise) and not b.pressed:
        return True

  return False


def lane_change_torque(*, button: bool, left_blinker: bool, right_blinker: bool) -> int:
  """Signed steering 'torque' that confirms a lane change in openpilot's desire helper.

  The E90 has no steering-torque sensor, so the confirmation is the steering-wheel
  button (VoiceControl) pressed with the blinker on: +1 toward a left change, -1 toward
  a right one, 0 otherwise. The gas pedal is deliberately not an input — pressing gas
  while signalling must not start a lane change.
  """
  if not button:
    return 0
  if left_blinker:
    return 1
  if right_blinker:
    return -1
  return 0


def temps_payload(cp_PT, cp_aux, servo):
  """bmw_temps plugin-bus payload (deg C): engine coolant and oil, plus the
  stepper servo's board temperature (STEERING_STATUS) when a servo is fitted."""
  out = {
    'coolant': round(cp_PT.vl["EngineData"]["TEMP_ENG"]),
    'oil': round(cp_PT.vl["EngineData"]["TEMP_EOI"]),
  }
  if servo:
    out['servo'] = round(cp_aux.vl['STEERING_STATUS']['TEMPERATURE'])
  return out


STEER_OFFSET_SOCKET = '/tmp/plugin_bus/steer_angle_offset'
STEER_OFFSET_PROBE_FRAMES = 100   # look for the publisher's socket once a second


class SteerOffsetListener:
  """Follows a steer_angle_offset publisher on the plugin bus (1 Hz), if one is
  running. The socket is looked for every STEER_OFFSET_PROBE_FRAMES; the
  subscription is drained every frame."""

  def __init__(self):
    self._sub = None
    self._probe_in = 0

  def poll(self):
    """The offset published since the last call, or None. Called every frame."""
    try:
      self._probe_in -= 1
      if self._probe_in <= 0:
        self._probe_in = STEER_OFFSET_PROBE_FRAMES
        present = os.path.exists(STEER_OFFSET_SOCKET)
        if self._sub is not None and not present:
          try:
            self._sub.close()
          except Exception:
            pass
          self._sub = None
        elif self._sub is None and present:
          from openpilot.selfdrive.plugins.plugin_bus import PluginSub
          self._sub = PluginSub(['steer_angle_offset'])
      if self._sub is not None:
        msg = self._sub.drain('steer_angle_offset')
        if msg is not None and 'offset' in msg[1]:
          return float(msg[1]['offset'])
    except Exception:
      pass
    return None


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    # vEgoCluster carries the dash's +CLUSTER_OFFSET; below 1 km/h the base
    # interface shows 0, or a stopped car reads 2 km/h (route 538).
    self.cluster_min_speed = CV.KPH_TO_MS
    can_define = CANDefine(DBC[CP.carFingerprint]['pt'])
    self.shifter_values = can_define.dv["TransmissionDataDisplay"]['ShiftLeverPosition']

    self.is_metric = None
    self.cruise_stalk_speed = 0
    self.cruise_stalk_resume = False
    self.cruise_stalk_cancel = False
    self.cruise_stalk_counter = 0
    self.prev_cruise_stalk_speed = 0
    self.prev_cruise_stalk_resume = self.cruise_stalk_resume
    self.prev_cruise_stalk_cancel = self.cruise_stalk_cancel
    self.resume_button_hold_frames = 0
    self.resume_press_engaged = False  # Was cruise engaged when resume button was first pressed?
    self.steer_fault_counter = 0  # Debounce: consecutive frames with raw fault bits set
    # Servo CONTROL_STATUS bit2, raw (no debounce): the servo has soft-offed and
    # ignores TorqueControl until it receives an Off. The carcontroller re-arms
    # on it (DESIGN.md: "Servo re-arm after soft-off").
    self.servo_soft_off = False
    self.steer_angle_offset = self._load_steer_angle_offset()
    self._offset_listener = SteerOffsetListener()

    self.other_buttons = False
    self.prev_other_buttons = False
    self.prev_gas_pressed = False
    self.cruise_state_enabled = False
    # openpilot's own enabled state (carControl.enabled), written by
    # CarController.update each frame (one frame stale here).
    self.op_enabled = False
    # The speed-stalk press in progress began with openpilot enabled and DCC
    # off: it re-engages DCC (LKA mode) and must not step MAX.
    self.speed_press_reengage = False
    self.dtc_mode = False

    # bmw_temps publisher (plugin bus), built on first use; 0.2 Hz.
    self._temp_pub = None
    self._last_temp_write = float('-inf')
    self._engine_seen = False  # no bmw_temps before the first EngineData frame (else a fake 0 degC)
    # bmw_fuel: DME injected-fuel counter -> instantaneous / drive consumption; 2 Hz.
    # The IJV_FU factor in the plugin DBC (uL per count) is the calibration; unreadable -> no fuel data.
    factor = read_ul_per_count(DBC[CP.carFingerprint]['pt'])
    self._fuel = FuelMeter(factor) if factor else None
    self._fuel_pub = None
    self._last_fuel_write = float('-inf')

  def _update_fuel(self, cp_PT, v_ego, now):
    """Feed the IJV_FU frames of this update to the fuel meter; publish bmw_fuel at 2 Hz."""
    if self._fuel is None:
      return
    try:
      # vl_all is a plain dict: a message is only in it once touched through vl (KeyError otherwise).
      # Values are physical uL (raw * DBC factor) as floats; FuelMeter recovers the raw count.
      cp_PT.vl["EngineData"]
      for v in cp_PT.vl_all["EngineData"]["IJV_FU"]:
        self._fuel.add(now, v)
      if now - self._last_fuel_write >= 0.5:
        payload = self._fuel.payload(v_ego, now)
        if payload is not None:
          self._last_fuel_write = now
          if self._fuel_pub is None:
            from openpilot.selfdrive.plugins.plugin_bus import PluginPub
            self._fuel_pub = PluginPub('bmw_fuel')
          self._fuel_pub.send(payload)
    except Exception:
      pass

  def update(self, can_parsers) -> structs.CarState:
    cp_PT = can_parsers[Bus.pt]
    cp_F = can_parsers[Bus.body]
    cp_aux = can_parsers[Bus.alt]

    # Update offset from any registered steer_angle_offset publisher (1 Hz)
    self._update_steer_angle_offset()

    ret = structs.CarState()

    # set these prev states at the beginning because they are used outside the update()
    self.prev_cruise_stalk_speed = self.cruise_stalk_speed
    self.prev_cruise_stalk_resume = self.cruise_stalk_resume
    self.prev_cruise_stalk_cancel = self.cruise_stalk_cancel

    ret.doorOpen = False
    ret.seatbeltUnlatched = False

    ret.brakePressed = cp_PT.vl["EngineAndBrake"]['BrakePressed'] != 0
    ret.parkingBrake = cp_PT.vl["Status_contact_handbrake"]["Handbrake_pulled_up"] != 0
    ret.gasPressed = cp_PT.vl['AccPedal']["AcceleratorPedalPressed"] != 0 or cp_PT.vl['AccPedal']["KickDownPressed"] != 0

    ret.vEgoRaw = cp_PT.vl['Speed']["VehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.vEgoCluster = ret.vEgo + CruiseSettings.CLUSTER_OFFSET * CV.KPH_TO_MS
    ret.standstill = not cp_PT.vl['Speed']["MovingForward"] and not cp_PT.vl['Speed']["MovingReverse"]
    ret.yawRate = cp_PT.vl['Speed']["YawRate"] * CV.DEG_TO_RAD
    ret.steeringRateDeg = cp_PT.vl["SteeringWheelAngle"]['SteeringSpeed']
    can_gear = int(cp_PT.vl["TransmissionDataDisplay"]['ShiftLeverPosition'])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    # Auto Lane Change counts on this: the first frame of a signal (Active 0, Idle 1) shows no blinker, 0.64 s of its three flashes
    blinker_on = cp_PT.vl["TurnSignals"]['TurnSignalActive'] != 0 and cp_PT.vl["TurnSignals"]['TurnSignalIdle'] == 0
    ret.leftBlinker = blinker_on and cp_PT.vl["TurnSignals"]['LeftTurn'] != 0
    ret.rightBlinker = blinker_on and cp_PT.vl["TurnSignals"]['RightTurn'] != 0

    self.dtc_mode = cp_PT.vl['StatusDSC_KCAN']['DTC_on'] != 0

    self.other_buttons = \
      cp_PT.vl["SteeringButtons"]['Volume_DOWN'] != 0 or cp_PT.vl["SteeringButtons"]['Volume_UP'] != 0 or \
      cp_PT.vl["SteeringButtons"]['Previous_down'] != 0 or cp_PT.vl["SteeringButtons"]['Next_up'] != 0 or \
      cp_PT.vl["SteeringButtons"]['VoiceControl'] != 0 or \
      self.prev_gas_pressed and not ret.gasPressed

    lc_button = cp_PT.vl["SteeringButtons"]['VoiceControl'] != 0
    ret.steeringPressed = lc_button or ret.gasPressed
    # lane-change confirmation: steering button only (gas still counts as driver input above)
    ret.steeringTorque = lane_change_torque(button=lc_button, left_blinker=ret.leftBlinker, right_blinker=ret.rightBlinker)

    ret.espDisabled = cp_PT.vl['StatusDSC_KCAN']['DSC_full_off'] != 0
    ret.cruiseState.available = not ret.espDisabled
    ret.cruiseState.nonAdaptive = False

    cruise_control_stal_msg = cp_PT.vl["CruiseControlStalk"]
    if self.CP.flags & BmwFlags.DYNAMIC_CRUISE_CONTROL:
      ret.steeringAngleDeg = cp_F.vl['SteeringWheelAngle_DSC']['SteeringPosition'] - self.steer_angle_offset
      ret.cruiseState.speed = cp_PT.vl["DynamicCruiseControlStatus"]['CruiseControlSetpointSpeed'] * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS)
      ret.cruiseState.enabled = cp_PT.vl["DynamicCruiseControlStatus"]['CruiseActive'] != 0
      cruise_control_stal_msg = cp_F.vl["CruiseControlStalk"]
    elif self.CP.flags & BmwFlags.NORMAL_CRUISE_CONTROL:
      ret.steeringAngleDeg = cp_PT.vl['SteeringWheelAngle']['SteeringPosition'] - self.steer_angle_offset
      ret.cruiseState.speed = cp_PT.vl["CruiseControlStatus"]['CruiseControlSetpointSpeed'] * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS)
      ret.cruiseState.enabled = cp_PT.vl["CruiseControlStatus"]['CruiseControlActiveFlag'] != 0
    ret.cruiseState.speedCluster = ret.cruiseState.speed + CruiseSettings.CLUSTER_OFFSET * CV.KPH_TO_MS
    if cruise_control_stal_msg['plus1'] != 0:
      self.cruise_stalk_speed = 1
    elif cruise_control_stal_msg['minus1'] != 0:
      self.cruise_stalk_speed = -1
    elif cruise_control_stal_msg['plus5'] != 0:
      self.cruise_stalk_speed = 5
    elif cruise_control_stal_msg['minus5'] != 0:
      self.cruise_stalk_speed = -5
    else:
      self.cruise_stalk_speed = 0
    self.cruise_stalk_resume = cruise_control_stal_msg['resume'] != 0
    self.cruise_stalk_cancel = cruise_control_stal_msg['cancel'] != 0
    self.cruise_stalk_counter = cruise_control_stal_msg['Counter_0x194']

    if self.is_metric is None and ret.cruiseState.enabled and ret.vEgo > 5:
      speed_ratio = ret.cruiseState.speed / ret.vEgo
      if 0.8 < speed_ratio < 1.2:
        self.is_metric = False
      elif 0.8 * CV.MPH_TO_KPH < speed_ratio < 1.2 * CV.MPH_TO_KPH:
        self.is_metric = True
        cruise_msg = "DynamicCruiseControlStatus" if (self.CP.flags & BmwFlags.DYNAMIC_CRUISE_CONTROL) else "CruiseControlStatus"
        ret.cruiseState.speed = cp_PT.vl[cruise_msg]['CruiseControlSetpointSpeed'] * CV.KPH_TO_MS
      else:
        ret.accFaulted = True

    ret.genericToggle = self.dtc_mode

    # Temps are not in stock CarState capnp — share via plugin bus for UI overlay
    # Publish at 0.2 Hz (every 5s) — temps change slowly
    now = time.monotonic()
    if not self._engine_seen:
      try:
        cp_PT.vl["EngineData"]   # registers the message; vl_all raises KeyError until touched
        self._engine_seen = bool(cp_PT.vl_all["EngineData"]["TEMP_ENG"])
      except Exception:
        pass
    if self._engine_seen and now - self._last_temp_write >= 5.0:
      self._last_temp_write = now
      try:
        if self._temp_pub is None:
          from openpilot.selfdrive.plugins.plugin_bus import PluginPub
          self._temp_pub = PluginPub('bmw_temps')
        self._temp_pub.send(temps_payload(cp_PT, cp_aux, bool(self.CP.flags & BmwFlags.STEPPER_SERVO_CAN)))
      except Exception:
        pass

    self._update_fuel(cp_PT, ret.vEgo, now)

    if self.CP.flags & BmwFlags.STEPPER_SERVO_CAN:
      ret.steeringTorqueEps = cp_aux.vl['STEERING_STATUS']['STEERING_TORQUE']
      ret.steeringAngleOffsetDeg = ret.steeringAngleDeg - cp_aux.vl['STEERING_STATUS']['STEERING_ANGLE']
      self.servo_soft_off = (int(cp_aux.vl['STEERING_STATUS']['CONTROL_STATUS']) & 0x4) != 0
      raw_fault = (int(cp_aux.vl['STEERING_STATUS']['DEBUG_STATES']) & 0xE0) != 0 or self.servo_soft_off
      self.steer_fault_counter = self.steer_fault_counter + 1 if raw_fault else 0
      ret.steerFaultTemporary = self.steer_fault_counter >= 10

    self.prev_gas_pressed = ret.gasPressed

    # Resume button: duration-based logic
    resume_button_events = []

    if self.cruise_stalk_resume:
      if not self.prev_cruise_stalk_resume:
        # Rising edge: capture whether cruise was already engaged at press time
        self.resume_button_hold_frames = 0
        self.resume_press_engaged = self.cruise_state_enabled
      else:
        self.resume_button_hold_frames += 1

    if not self.cruise_stalk_resume and self.prev_cruise_stalk_resume:
      if self.resume_button_hold_frames >= RESUME_LONG_PRESS_FRAMES:
        resume_button_events.append(structs.CarState.ButtonEvent(
          pressed=True,
          type=ButtonType.gapAdjustCruise
        ))
        resume_button_events.append(structs.CarState.ButtonEvent(
          pressed=False,
          type=ButtonType.gapAdjustCruise
        ))
      elif self.resume_press_engaged:
        # Short press while DCC engaged: switch speedlimitd's mode
        toggle_speed_limit_confirm()
      else:
        resume_button_events.append(structs.CarState.ButtonEvent(
          pressed=True,
          type=ButtonType.resumeCruise
        ))
        resume_button_events.append(structs.CarState.ButtonEvent(
          pressed=False,
          type=ButtonType.resumeCruise
        ))

    # Speed stalk: a press that begins in LKA (openpilot enabled, DCC off) is
    # the driver bringing DCC back up. Stock VCruiseHelper steps MAX on every
    # accelCruise/decelCruise release (and on its long-press timers) while
    # enabled, so that press is withheld from openpilot entirely, press and
    # release. MAX changes only on presses that begin with DCC engaged.
    if self.cruise_stalk_speed != 0 and self.prev_cruise_stalk_speed == 0:
      self.speed_press_reengage = self.op_enabled and not self.cruise_state_enabled
    speed_buttons = [] if self.speed_press_reengage else [
      *create_button_events(self.cruise_stalk_speed > 0, self.prev_cruise_stalk_speed > 0, {1: ButtonType.accelCruise}),
      *create_button_events(self.cruise_stalk_speed < 0, self.prev_cruise_stalk_speed < 0, {1: ButtonType.decelCruise}),
    ]
    if self.cruise_stalk_speed == 0:
      self.speed_press_reengage = False   # the release frame was the last one withheld

    ret.buttonEvents = [
      *speed_buttons,
      *create_button_events(self.cruise_stalk_cancel, self.prev_cruise_stalk_cancel, {1: ButtonType.cancel}),
      *create_button_events(self.other_buttons, self.prev_other_buttons, {1: ButtonType.altButton2}),
      *resume_button_events
      ]

    self.cruise_state_enabled = ret.cruiseState.enabled
    self.prev_other_buttons = self.other_buttons
    return ret

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    return should_button_enable(buttonEvents,
                                dcc_engaged=self.cruise_state_enabled,
                                dcc_engaged_prev=self.out.cruiseState.enabled,
                                v_ego=self.out.vEgo,
                                min_enable_speed=self.CP.minEnableSpeed,
                                lka_available=bool(self.CP.flags & BmwFlags.STEPPER_SERVO_CAN))

  @staticmethod
  def _load_steer_angle_offset():
    """Load persisted offset from plugin data dir. Falls back to 0."""
    try:
      from config import read_plugin_param
      val = read_plugin_param('bmw_e9x_e8x', 'SteerAngleOffset')
      return float(val) if val else 0.0
    except Exception:
      return 0.0

  def _update_steer_angle_offset(self):
    """Update offset from any registered publisher on the steer_angle_offset topic."""
    new_offset = self._offset_listener.poll()
    if new_offset is not None and new_offset != self.steer_angle_offset:
      self.steer_angle_offset = new_offset
      try:
        from config import write_plugin_param
        write_plugin_param('bmw_e9x_e8x', 'SteerAngleOffset', '%.4f' % new_offset)
      except Exception:
        pass

  @staticmethod
  def get_can_parsers(CP):
    # Always subscribe to both DCC and NCC cruise messages (with nan = no timeout).
    # Fingerprinting may misclassify cruise type if the ECU is slow to wake;
    # subscribing to both prevents canValid failures from unsubscribed messages
    # being lazily accessed via vl[] in update().
    #
    # A message first touched through vl[] gets its rate LEARNED by the parser,
    # once, from the first >= 3 frames spanning > 1 s; the timeout is then ten
    # periods of that guess for the rest of the drive. Fine for the periodic
    # messages, wrong for anything event-driven: Status_contact_handbrake is a
    # 0.2 Hz heartbeat plus a frame per handbrake change, and three change
    # frames at ignition taught the parser 3.2 Hz (route 501, 2026-10-25) --
    # every 5 s heartbeat gap then timed out, canValid dropped 38 % of the
    # drive and selfdrived raised canError ("Unknown Vehicle Variant", a
    # no-entry + immediate disable). Declare the slow/event-driven messages
    # with their nominal rate so nothing is guessed.
    pt_messages = [
      ("TurnSignals", float('nan')),
      ("DynamicCruiseControlStatus", float('nan')),
      ("CruiseControlStatus", float('nan')),
      ("CruiseControlStalk", float('nan')),
      ("Status_contact_handbrake", 0.2),   # 5 s heartbeat + change events -> 50 s timeout
      ("SteeringButtons", 1),              # 1 Hz idle + bursts while pressed -> 10 s timeout
      ("TerminalStatus", float('nan')),    # 0x130 CAS ignition/terminal state (ST_KL15_HW etc.), 10 Hz, no timeout;
                                           # for future BMW platforms -- the panda still takes ignition from the KL15 wire
    ]
    fcan_messages = [
      ("CruiseControlStalk", float('nan')),
      ("SteeringWheelAngle_DSC", float('nan')),
    ]
    servo_can_messages = []

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus.PT_CAN),
      Bus.body: CANParser(DBC[CP.carFingerprint][Bus.body], fcan_messages, CanBus.F_CAN),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.alt], servo_can_messages, CanBus.SERVO_CAN),
    }
