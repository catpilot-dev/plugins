"""BMW LKA mode — two-stage disengagement via the selfdrived.events_filter hook.

  FULL (lat+long, DCC on) --cancel/brake/DCC drop--> LKA (lat only) --cancel--> OFF

Strips only pedalPressed, buttonCancel, resumeBlocked, wrongGear and
startupCruiseCanceled, each under its own condition; every other event passes
through and still disengages. Without a stepper servo there is no LKA:
openpilot follows DCC. DESIGN.md: "LKA mode".
"""


# CarInterface's ret.minEnableSpeed, in m/s. Duplicated from
# bmw.values.CruiseSettings rather than imported: this module runs inside
# selfdrived, whose import graph must stay clear of the car interface.
# tests/test_lka_mode.py guards the two against drift.
MIN_ENABLE_SPEED = 30. / 3.6

# bmw.values.BmwFlags.STEPPER_SERVO_CAN, duplicated for the same reason.
STEPPER_SERVO_CAN = 1


def _load_car_params():
  import openpilot.cereal.messaging as messaging
  from opendbc.car.structs import car
  from openpilot.common.params import Params
  return messaging.log_from_bytes(Params().get("CarParams"), car.CarParams)


def _servo_from_car_params():
  """Is a stepper servo fitted? Unreadable CarParams count as no: that fails
  toward stock disengagement, never toward a phantom LKA."""
  try:
    return bool(_load_car_params().flags & STEPPER_SERVO_CAN)
  except Exception:
    return False


class LkaModeFilter:
  def __init__(self, servo):
    # LKA exists only with a servo to steer with.
    self.servo = servo
    # True iff the most recent cancel rising edge occurred while already in
    # LKA (openpilot enabled, DCC off) — only such a press may disengage.
    self.cancel_press_in_lka = False

  def filter(self, events, CS, CS_prev, op_enabled):
    from openpilot.cereal import log
    from opendbc.car.structs import car
    EventName = log.OnroadEvent.EventName

    # False alert on this car; stripped in every state, so keep it before the early returns.
    startup = getattr(EventName, 'startupCruiseCanceled', None)
    if startup is not None and startup in events.events:
      events.events[:] = [e for e in events.events if e != startup]

    if not self.servo:
      # No LKA: brake and cancel disengage as stock, a DCC drop on its own needs pcmDisable.
      if op_enabled and not CS.cruiseState.enabled:
        events.add(EventName.pcmDisable)
      self._gear_disengage(events, CS, op_enabled)
      return

    ButtonType = car.CarState.ButtonEvent.Type
    dcc_on = CS.cruiseState.enabled
    for be in CS.buttonEvents:
      if be.type == ButtonType.cancel and be.pressed:
        self.cancel_press_in_lka = op_enabled and not dcc_on

    if not op_enabled:
      # The sub-30 stalk engage gesture lands on the same frame as stock's resumeBlocked on a
      # fresh boot. Clear it on exactly those frames, never for resume or at DCC speeds.
      if not dcc_on and CS.vEgo < MIN_ENABLE_SPEED and any(
          be.type in (ButtonType.accelCruise, ButtonType.decelCruise) and not be.pressed
          for be in CS.buttonEvents):
        events.events[:] = [e for e in events.events if e != EventName.resumeBlocked]
      return  # stock entry behavior otherwise untouched

    strip = {EventName.pedalPressed}
    if not (self.cancel_press_in_lka and not dcc_on):
      strip.add(EventName.buttonCancel)

    if not dcc_on:
      # The only thing that clears CC.longActive in LKA. Without it ExcessiveActuationCheck
      # judges the driver's own braking and locks openpilot out (route 411 seg 5).
      events.add(EventName.gasPressedOverride)

    events.events[:] = [e for e in events.events if e not in strip]
    self._gear_disengage(events, CS, op_enabled)

  @staticmethod
  def _gear_disengage(events, CS, op_enabled):
    # Any definite gear but Drive disengages at once. `unknown` (a CAN glitch) stays with
    # stock's soft-disable, so a one-frame dropout cannot disengage.
    from openpilot.cereal import log
    from opendbc.car.structs import car
    EventName = log.OnroadEvent.EventName
    GearShifter = car.CarState.GearShifter
    if op_enabled and CS.gearShifter not in (GearShifter.drive, GearShifter.unknown):
      events.events[:] = [e for e in events.events if e != EventName.wrongGear]
      events.add(EventName.pcmDisable)


# Built on the first hook call: selfdrived's hook passes no CarParams, and
# selfdrived blocks on the CarParams param before its first update.
_filter = None


def on_events_filter(default, events, CS, CS_prev, op_enabled):
  """Hook callback: selfdrived.events_filter (end of SelfdriveD.update_events)."""
  global _filter
  if _filter is None:
    _filter = LkaModeFilter(servo=_servo_from_car_params())
  _filter.filter(events, CS, CS_prev, op_enabled)
  return default
