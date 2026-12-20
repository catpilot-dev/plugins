"""Fuel consumption from the DME injected-fuel counter (EngineData 0x1D0, IJV_FU).

IJV_FU is a 16-bit counter of injected fuel that wraps about once a minute. Its DBC factor is the
calibration, in uL of fuel per count (calibrated against a fill-up: ~1.0): the CAN parser hands out
physical uL values (raw * factor) and FuelMeter recovers the raw count from them, integrates the
wrapped deltas and keeps a 1 s window for the instantaneous rate. Pure Python, no opendbc or
plugin-bus imports: carstate feeds it and publishes.
"""
import re
from collections import deque

_IJV_FU_RE = re.compile(r'^\s*SG_\s+IJV_FU\s*:\s*\d+\|\d+@\d[+-]\s*\(\s*([0-9.+\-eE]+)\s*,')

WINDOW_S = 1.0       # instantaneous-rate window
GAP_S = 1.0          # no frame for longer than this: re-seed the counter, source counts as frozen
MIN_L100_KMH = 5.0   # below this speed l100 is meaningless


def read_ul_per_count(dbc_path):
  """The IJV_FU factor (uL per count) from the plugin DBC, or None when the file or the signal is
  missing or the factor is not positive. Parsed straight from the SG_ line: the plugin suite runs
  with opendbc stubbed, and the line format is fixed by the DBC grammar."""
  try:
    with open(dbc_path) as f:
      for line in f:
        m = _IJV_FU_RE.match(line)
        if m:
          factor = float(m.group(1))
          return factor if factor > 0 else None
  except (OSError, ValueError):
    pass
  return None


class FuelMeter:
  def __init__(self, factor: float):
    """factor: uL per count (the IJV_FU factor in the DBC)."""
    self._factor = float(factor)
    self._prev = None          # last raw counter value
    self._last_t = None        # time of the last frame
    self._window = deque()     # (t, cumulative counts)
    self._cum = 0              # cumulative counts since the first frame
    self._frames = 0           # frames since the last (re)seed

  def add(self, t: float, value_ul: float) -> None:
    """One 0x1D0 frame; t in monotonic seconds, value_ul the parser's physical IJV_FU (raw * factor)."""
    counter = int(round(value_ul / self._factor)) & 0xFFFF
    if self._prev is None or self._last_t is None or t - self._last_t > GAP_S:
      # first frame, or a gap (card restart / CAN dropout): the delta is unknowable
      self._window.clear()
      self._frames = 0
    else:
      self._cum += (counter - self._prev) & 0xFFFF
    self._prev = counter
    self._last_t = t
    self._frames += 1
    self._window.append((t, self._cum))
    # keep one sample at or before the window start as the rate baseline
    while len(self._window) > 2 and self._window[1][0] <= t - WINDOW_S:
      self._window.popleft()

  def payload(self, v_ego: float, now: float) -> dict | None:
    """The bmw_fuel payload, or None without a usable rate (fewer than two frames since the last
    gap, or the newest frame older than GAP_S at `now`)."""
    if self._frames < 2 or self._last_t is None or now - self._last_t > GAP_S:
      return None
    (t0, c0), (t1, c1) = self._window[0], self._window[-1]
    span = t1 - t0
    if span <= 0:
      return None
    lph = (c1 - c0) / span * self._factor * 1e-6 * 3600.0
    v_kmh = v_ego * 3.6
    l100 = lph / v_kmh * 100.0 if v_kmh >= MIN_L100_KMH else None
    return {'lph': lph, 'l100': l100, 'drive_l': self._cum * self._factor * 1e-6}
