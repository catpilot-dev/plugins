"""The speedlimitd MAX rule — pure functions, no I/O, no clock of their own.

MAX is the allowable maximum speed the driving screen shows and the planner
obeys: the road limit plus its comfort offset, a curve cap, or the driver's
manual set speed. This module holds the arithmetic; speedlimitd.py feeds it and
publishes the result in speedLimitState (maxKph / maxLabel).

Spec: docs/superpowers/specs/2026-12-17-speedlimitd-max-block-design.md
"""
import math

# A VISION limit change (rise or dip) must hold this long before it is applied.
# Sized from the published limit of routes 5a0..5ba (6.4 h, 802 VISION changes,
# 205 of them back at the prior value within 5 s): 4.5 s is the smallest hold
# >= 3.0 s that removes >= 90 % of those (93 %; 3.0 s removes 66 %, 4.0 s 85 %).
VISION_HOLD_S = 4.5

MODE_SPEEDLIMITD = 'speedlimitd'
MODE_MANUAL = 'manual'


def offset_percent(limit_kph: float) -> int:
  """Tiered comfort offset: +15 % below 80 km/h, +10 % from 80 km/h."""
  return 15 if limit_kph < 80 else 10


def _round_half_up(x: float) -> int:
  return int(math.floor(x + 0.5))


def compute_max(mode: str, road_limit_kph: float, road_label: str, safety_capped: bool,
                curve_cap_kph: float, set_kph: float) -> tuple[int, str]:
  """Return (maxKph, label). maxKph 0 means "nothing to show": the consumers
  fall back to the stock set speed (label MANUAL).

  speedlimitd mode: road limit plus offset (none when safety_capped); a curve
  cap below that, or any curve cap when there is no road limit, wins as CURVE.
  manual mode: only a curve cap below the driver's set speed shows (CURVE)."""
  if mode == MODE_SPEEDLIMITD:
    if road_limit_kph > 0:
      pct = 0 if safety_capped else offset_percent(road_limit_kph)
      road_max = _round_half_up(road_limit_kph * (100 + pct) / 100.0)
      if 0 < curve_cap_kph < road_max:
        return _round_half_up(curve_cap_kph), 'CURVE'
      return road_max, road_label
    if curve_cap_kph > 0:
      return _round_half_up(curve_cap_kph), 'CURVE'
    return 0, 'MANUAL'
  if 0 < curve_cap_kph < set_kph:
    return _round_half_up(curve_cap_kph), 'CURVE'
  return 0, 'MANUAL'


class VisionHold:
  """Steadiness gate for the road limit.

  OSM values pass at once. A VISION value (and any change to or from the
  currently applied (limit, label) that involves VISION) is returned only after
  the new value has held continuously for hold_s; a flicker that reverts, or a
  different candidate, restarts the wait. The first value ever seen is applied
  immediately (nothing to hold against)."""

  def __init__(self, hold_s: float = VISION_HOLD_S):
    self.hold_s = hold_s
    self._applied: tuple[float, str] | None = None
    self._cand: tuple[float, str] | None = None
    self._cand_since = 0.0

  def update(self, limit_kph: float, label: str, now: float) -> tuple[float, str]:
    new = (limit_kph, label)
    if self._applied is None or label == 'OSM':
      self._applied = new
      self._cand = None
      return new
    if new == self._applied:
      self._cand = None
      return self._applied
    if new != self._cand:
      self._cand = new
      self._cand_since = now
    if now - self._cand_since >= self.hold_s - 1e-9:
      self._applied = new
      self._cand = None
    return self._applied
