"""The speedlimitd MAX rule — pure functions, no I/O, no clock of their own.

MAX is the allowable maximum speed the driving screen shows and the planner
obeys: the road limit plus its comfort offset, the exit MAX, a curve cap, or the
driver's manual set speed. This module holds the arithmetic; speedlimitd.py feeds it and
publishes the result in speedLimitState (maxKph / maxLabel).

Spec: docs/superpowers/specs/2026-12-17-speedlimitd-max-block-design.md
"""
import math
from collections import deque

# Sibling module: bare name on the device, package form in the dev/test layout (as in speedlimitd.py).
try:
  from exit_slow import RAMP_MAX_KPH
except ImportError:
  from plugins.speedlimitd.exit_slow import RAMP_MAX_KPH

# A VISION limit change (rise or dip) must hold this long before it is applied.
# 2026-12-17: 3.0 s (was 4.5 s, sized from routes 5a0..5ba: smallest hold >= 3.0 s removing
# >= 90 % of the 5-s flickers). The first drive (5bb) found 4.5 s slow; replayed on 5a0..5bb,
# 3.0 s plus the same-name guard (VisionHold, below) gives today's false-drop count with
# faster rises and drops where the road name changes.
VISION_HOLD_S = 3.0

MODE_SPEEDLIMITD = 'speedlimitd'
MODE_MANUAL = 'manual'
RAMP_MIN_LIMIT_KPH = 40   # a guess of 30 (one lane) is not raised on a ramp


def offset_percent(limit_kph: float) -> int:
  """Tiered comfort offset: +15 % below 80 km/h, +10 % from 80 km/h."""
  return 15 if limit_kph < 80 else 10


def round_half_up(x: float) -> int:
  return int(math.floor(x + 0.5))


def _road_max(road_limit_kph: float) -> int:
  return round_half_up(road_limit_kph * (100 + offset_percent(road_limit_kph)) / 100.0)


def ramp_raises(road_limit_kph: float, road_label: str) -> bool:
  """On a ramp, RAMP_MAX_KPH raises this road MAX: a guessed limit of 40 or more whose MAX is below it."""
  return road_label == 'VISION' and road_limit_kph >= RAMP_MIN_LIMIT_KPH and _road_max(road_limit_kph) < RAMP_MAX_KPH


def compute_max(mode: str, road_limit_kph: float, road_label: str,
                curve_cap_kph: float, set_kph: float, exit_max_kph: float = 0,
                ramp: bool = False) -> tuple[int, str]:
  """Return (maxKph, label). maxKph 0 means "nothing to show": the consumers
  fall back to the stock set speed (label MANUAL).

  speedlimitd mode: road limit plus offset (always); on a ramp (`ramp`, exit_slow.OnRamp) a
  VISION limit of 40 or more gives at least RAMP_MAX_KPH, no offset on top; an exit MAX
  (exit_slow.py, no offset, 0 = none) below the road MAX wins as EXIT; a curve cap below
  either, or any curve cap when there is no road limit, wins as CURVE.
  manual mode: only a curve cap below the driver's set speed shows (CURVE).
  The curve cap is rounded to 1 km/h before it is compared."""
  curve = round_half_up(curve_cap_kph)
  if mode == MODE_SPEEDLIMITD:
    if road_limit_kph > 0:
      road_max = _road_max(road_limit_kph)
      if ramp and ramp_raises(road_limit_kph, road_label):
        road_max = RAMP_MAX_KPH
      if 0 < exit_max_kph < road_max:
        road_max, road_label = round_half_up(exit_max_kph), 'EXIT'
      return (curve, 'CURVE') if 0 < curve < road_max else (road_max, road_label)
    return (curve, 'CURVE') if curve > 0 else (0, 'MANUAL')
  return (curve, 'CURVE') if 0 < curve < set_kph else (0, 'MANUAL')


NAME_GUARD_S = 15.0   # a same-name VISION drop is ignored for at most this long (continuous raw drop)
LANE_CHANGE_WINDOW_S = 3.0   # a lane change from this long before the raw drop first appeared (until now) releases the guard


class VisionHold:
  """Steadiness gate for the road limit.

  OSM values pass at once. A VISION limit is applied only once the raw value has stayed
  on ONE side of the applied value for hold_s: a drop applies when the raw has been
  continuously BELOW the applied value that long (the highest raw seen in that window is
  applied); a rise when it has been continuously ABOVE (the lowest raw seen). So a staircase
  80 -> 70 -> 60 is applied hold_s after it first went below, and a flicker that returns to
  the applied value, however brief, restarts the wait. A VISION label over an applied OSM
  value of the same limit is held the same way. The first value ever seen is applied
  immediately (nothing to hold against).

  Same-name guard (5bb, 2026-12-17; name_guard_s > 0 and a road name passed): a VISION DROP is
  also ignored while the matched road name is unchanged since the current limit was applied,
  for at most name_guard_s seconds of continuous raw drop; after that it applies through the
  normal path. Lane-count flips (4 -> 2 at junctions, faded markings) on the same named road
  are the false drops it removes. An unknown (empty) name at either end, a name change, a
  rise, and OSM are not guarded. guard_remaining is the seconds of guard left while it
  holds (else 0.0), for telemetry.

  (An earlier rule restarted the wait on every NEW candidate; on routes 5a0..5ba that left
  the applied limit above the raw guess for up to 16 s.)

  Lane-change release (user rule 2026-12-18): exits and ramps change the road name late, but the
  driver signals first. While the guard holds, a lane change (blinker, either side, or laneChangeState
  not off: the caller's `lane_change` flag) seen from LANE_CHANGE_WINDOW_S before the raw drop first
  appeared until now releases it: the drop applies through the normal hold, whatever the name.
  last_release names why a drop was applied through the guard's release rules, for telemetry:
  'lane_change' | 'name_change' | 'empty_name' | 'expiry' ('' = the guard was not involved).

  The guard's name is the road name last seen STEADY (>= hold_s, non-empty) while raw == applied
  (5bd: a limit applied while the OSM way was not matched, with the road named afterwards, must still
  be guarded; a one-tick adjacent-way blip must not rewrite it); an empty name never erases it, and
  an empty CURRENT name releases the guard (exits are unnamed)."""

  def __init__(self, hold_s: float = VISION_HOLD_S, name_guard_s: float = 0.0, lane_window_s: float = LANE_CHANGE_WINDOW_S):
    self.hold_s = hold_s
    self.lane_window_s = lane_window_s
    self.last_release = ''
    self._lc_t = None                    # last time a lane change was seen
    self.name_guard_s = name_guard_s
    self.guard_remaining = 0.0
    self._applied: tuple[float, str] | None = None
    self._applied_name = ''
    self._name_cand = ''
    self._name_since = 0.0
    self._hist: deque = deque()          # (t, limit, label) since the last OSM / reset

  def _run(self, pred, agg):
    """(start_t, aggregate) of the newest unbroken run of entries satisfying pred."""
    start, val = None, None
    for t, lim, lab in reversed(self._hist):
      if lab != 'VISION' or not pred(lim):
        break
      start = t
      val = lim if val is None else agg(val, lim)
    return start, val

  def update(self, limit_kph: float, label: str, now: float, road_name: str = '', lane_change: bool = False) -> tuple[float, str]:
    self.guard_remaining = 0.0
    self.last_release = ''
    if lane_change:
      self._lc_t = now
    if road_name != self._name_cand:
      self._name_cand, self._name_since = road_name, now
    if self._applied is not None and road_name and now - self._name_since >= self.hold_s - 1e-9 and (limit_kph, label) == self._applied:
      self._applied_name = road_name     # the name follows the car once it has been steady for hold_s (a one-tick adjacent-way blip must not rewrite it)
    if self._applied is None or label == 'OSM':
      self._applied = (limit_kph, label)
      self._applied_name = road_name
      self._hist.clear()
      return self._applied
    self._hist.append((now, limit_kph, label))
    while self._hist and now - self._hist[0][0] > 4.0 * self.hold_s + 10.0 + self.name_guard_s:
      self._hist.popleft()
    a_lim, a_lab = self._applied
    drop = False
    if limit_kph < a_lim:
      start, val = self._run(lambda v: v < a_lim, max)
      drop = True
    elif limit_kph > a_lim:
      start, val = self._run(lambda v: v > a_lim, min)
    elif a_lab != label:                 # same limit, OSM -> VISION
      start, val = self._run(lambda v: v == a_lim, max)
    else:
      return self._applied
    if start is not None and now - start >= self.hold_s - 1e-9:
      if drop and self.name_guard_s > 0 and self._applied_name:
        if not road_name:
          self.last_release = 'empty_name'
        elif road_name != self._applied_name:
          self.last_release = 'name_change'
        elif self._lc_t is not None and self._lc_t >= start - self.lane_window_s - 1e-9:
          self.last_release = 'lane_change'
        elif now - start >= self.name_guard_s - 1e-9:
          self.last_release = 'expiry'
        else:
          self.guard_remaining = self.name_guard_s - (now - start)
          return self._applied
      self._applied = (val, 'VISION')
      self._applied_name = road_name
    return self._applied
