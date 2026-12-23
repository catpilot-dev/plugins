"""Auto Lane Change: start a lane change by itself at the end of the third flash (hook desire.lane_change_confirm).

Runs in modeld: standard library only, nothing from the UI. DESIGN.md: "Auto Lane Change".
"""
import math
import os

_PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))

DT = 0.05  # s per call (modeld, 20 Hz)
AUTO_AFTER_S = 1.28  # s after the blinker shows in carState = end of the third flash; the law asks for at least three
OTHER_SIDE_S = 3.0  # s: a signal this soon after one to the other side never starts by itself
MIN_SPEED = 50 / 3.6  # m/s
READ_EVERY = 20  # calls between two reads of the toggle file

_AUTO_AFTER_CALLS = math.ceil(AUTO_AFTER_S / DT)
_OTHER_SIDE_CALLS = round(OTHER_SIDE_S / DT) + 1  # a gap of exactly 3 s still blocks


class AutoLaneChange:
  def __init__(self):
    self._was_on = True  # any blinker on the last call; unknown at first, so a signal must be seen to begin
    self._counting = None  # 'left' / 'right' while a signal is being counted
    self._calls = 0  # since that signal began
    self._since = {'left': _OTHER_SIDE_CALLS, 'right': _OTHER_SIDE_CALLS}  # calls with that blinker off

  def update(self, enabled, left, right, v_ego, brake, lateral_active) -> bool:
    """True on the one call that starts the change. Every call counts as DT, so a dropped frame only makes it later."""
    side = None if bool(left) == bool(right) else ('left' if left else 'right')
    allowed = bool(enabled and lateral_active and not brake)
    begins = side is not None and not self._was_on
    self._was_on = bool(left or right)

    if begins and allowed and self._since['right' if left else 'left'] >= _OTHER_SIDE_CALLS:
      self._counting, self._calls = side, 0
    elif side != self._counting or not allowed:
      self._counting = None  # until the next signal
    else:
      self._calls += 1

    for name, on in (('left', left), ('right', right)):
      self._since[name] = 0 if on else self._since[name] + 1

    if self._counting is None or self._calls < _AUTO_AFTER_CALLS:
      return False
    self._counting = None  # once per signal, also when too slow
    return bool(v_ego >= MIN_SPEED)


def _read_enabled() -> bool:
  """data/AutoLaneChange, written by the Driving-panel toggle: only '1' is on."""
  try:
    with open(os.path.join(_PLUGIN_DIR, 'data', 'AutoLaneChange')) as f:
      return f.read().strip() == '1'
  except (OSError, ValueError):  # ValueError: undecodable bytes
    return False


_auto = AutoLaneChange()
_enabled = False
_calls = 0


def on_lane_change_confirm(result, carstate, lateral_active):
  """Hook callback: desire.lane_change_confirm (every DesireHelper.update)."""
  global _enabled, _calls
  if _calls % READ_EVERY == 0:
    _enabled = _read_enabled()
  _calls += 1
  start = _auto.update(_enabled, carstate.leftBlinker, carstate.rightBlinker, carstate.vEgo, carstate.brakePressed, lateral_active)
  return True if start else result
