"""Home screen stats rows: hours under 10 with a decimal, and columns that never touch."""
import importlib.util
import os
import sys
from types import SimpleNamespace

import pytest

_spec = importlib.util.spec_from_file_location('drive_stats_fuel_helpers', os.path.join(os.path.dirname(__file__), 'test_drive_stats_fuel.py'))
_helpers = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_helpers)
ds = _helpers.ds


@pytest.mark.parametrize('minutes, text', [
  (0, "0"), (29, "0.5"), (60, "1.0"), (90, "1.5"), (594, "9.9"), (598, "10"), (600, "10"), (1234, "21"),
])
def test_hours_text(ds, minutes, text):
  assert ds.hours_text(minutes) == text


def _edges(centers, widths):
  return [(c - w / 2, c + w / 2) for c, w in zip(centers, widths, strict=True)]


def test_equal_columns_when_they_fit(ds):
  assert ds.column_centers(0, 600, [100, 80, 100]) == [100, 300, 500]


def test_wide_neighbours_get_a_gap(ds):
  widths = [125, 78, 165, 160]   # 11.7 km / 25 Min / engaged / L/100km in the 636 px panel
  e = _edges(ds.column_centers(10, 636, widths), widths)
  gaps = [b[0] - a[1] for a, b in zip(e, e[1:])]
  assert min(gaps) >= ds.MIN_COL_GAP
  assert max(gaps) - min(gaps) < 1e-6
  assert e[0][0] >= 10 and e[-1][1] <= 646


def test_too_wide_row_stays_centred(ds):
  widths = [300, 300, 300]
  e = _edges(ds.column_centers(0, 600, widths), widths)
  assert e[0][0] + e[-1][1] == pytest.approx(600)


def test_columns_drawn_apart(ds):
  drawn = []
  sys.modules['openpilot.system.ui.lib.text_measure'].measure_text_cached = \
    lambda font, text, size: SimpleNamespace(x=len(text) * size * 0.57, y=size)
  ds.rl.Vector2 = lambda x, y: (x, y)
  ds.rl.draw_text_ex = lambda font, text, pos, size, spacing, color: drawn.append((text, pos[0], pos[0] + len(text) * size * 0.57))
  ds.DriveStatsWidget._draw_stat_cols(0, 0, 636, [("11.6", "km"), ("22", "Min"), ("75%", "engaged"), ("10.6", "L/100km")], None, None)
  units = [d for d in drawn if d[0] in ("engaged", "L/100km")]
  assert units[1][1] - units[0][2] >= ds.MIN_COL_GAP
