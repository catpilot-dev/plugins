"""Home screen Last Drive row: the fourth cell (average L/100km) from .last_drive_fuel.json.

drive_stats needs raylib and the openpilot UI stack, so they are stubbed (as in test_drive_tracker.py)
and the module is loaded from its file.
"""
import importlib.util
import json
import os
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PLUGINS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _dir in (_PLUGINS_DIR, os.path.join(_PLUGINS_DIR, 'ui_mod')):  # config.py and brand_logo.py, on the path at runtime
  if _dir not in sys.path:
    sys.path.insert(0, _dir)

_MOD_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'drive_stats.py')


class _Widget:
  def __init__(self):
    pass


@pytest.fixture
def ds(monkeypatch, tmp_path):
  for name in ('raylib_nb', 'openpilot', 'openpilot.common', 'openpilot.common.params', 'openpilot.system',
               'openpilot.system.ui', 'openpilot.system.ui.lib', 'openpilot.system.ui.lib.application',
               'openpilot.system.ui.lib.text_measure', 'openpilot.system.ui.lib.multilang',
               'openpilot.system.ui.widgets'):
    monkeypatch.setitem(sys.modules, name, MagicMock())
  sys.modules['openpilot.system.ui.lib.multilang'].tr = lambda s: s
  sys.modules['openpilot.system.ui.widgets'].Widget = _Widget
  spec = importlib.util.spec_from_file_location('drive_stats_under_test', _MOD_PATH)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  mod.LAST_DRIVE_FUEL_FILE = str(tmp_path / '.last_drive_fuel.json')
  return mod


def _fuel(*entries):
  return {'version': 1, 'drives': [{'start_time': t, 'fuel_l': f} for t, f in entries]}


DRIVE = {'start_time': 1000, 'distance_m': 27000}


def test_cell_matches(ds):
  assert ds.fuel_cell(DRIVE, _fuel((1000.5, 2.457))) == ("9.1", "L/100km")


def test_match_older_entry(ds):
  fuel = _fuel((1000.5, 2.457), (5000, 0.01))
  assert ds.fuel_cell(DRIVE, fuel) == ("9.1", "L/100km")


def test_nearest_entry_wins(ds):
  fuel = _fuel((1001.5, 5.4), (1000.2, 2.457))
  assert ds.fuel_cell(DRIVE, fuel) == ("9.1", "L/100km")


def test_mismatched_start_time_hides_cell(ds):
  assert ds.fuel_cell(DRIVE, _fuel((1000 + 2.5, 2.457))) is None
  assert ds.fuel_cell(DRIVE, _fuel((1000 + 2.0, 2.457))) is None    # strictly inside 2.0 s


def test_short_drive_hides_cell(ds):
  assert ds.fuel_cell({'start_time': 1000, 'distance_m': 999}, _fuel((1000, 0.05))) is None
  assert ds.fuel_cell({'start_time': 1000, 'distance_m': 1000}, _fuel((1000, 0.05))) == ("5.0", "L/100km")


@pytest.mark.parametrize('fuel', [None, {}, {'version': 1}, {'version': 1, 'drives': [{'start_time': 'x'}]},
                                  {'version': 1, 'drives': [None, 3]}, {'version': 1, 'drives': [{'start_time': 1000}]}])
def test_bad_fuel_data_gives_no_cell(ds, fuel):
  assert ds.fuel_cell(DRIVE, fuel) is None


def test_no_drive_start_time_gives_no_cell(ds):
  assert ds.fuel_cell({'distance_m': 27000}, _fuel((1000, 2.4))) is None


def _widget(ds, drive, fuel):
  w = object.__new__(ds.DriveStatsWidget)
  w._last_drive = drive
  w._fuel = fuel
  w._is_metric = True
  w.cols = None

  def capture(x, y, width, cols, font_bold, font_normal):
    w.cols = cols
  w._draw_stat_cols = capture
  return w


def test_corrupt_file_three_cells(ds):
  w = _widget(ds, dict(DRIVE, duration_s=2520, engaged_m=25000), None)
  w._render_last_drive_row(0, 0, 1000, None, None)
  assert len(w.cols) == 3
  w = _widget(ds, dict(DRIVE, duration_s=2520, engaged_m=25000), _fuel((1000.5, 2.457)))
  w._render_last_drive_row(0, 0, 1000, None, None)
  assert len(w.cols) == 4 and w.cols[3] == ("9.1", "L/100km")


def test_fuel_file_reload_follows_mtime(ds):
  w = object.__new__(ds.DriveStatsWidget)
  w._fuel = None
  w._fuel_mtime = None
  with open(ds.LAST_DRIVE_FUEL_FILE, 'w') as f:
    json.dump(_fuel((1000.5, 2.457)), f)
  w._maybe_reload_fuel()
  assert w._fuel == _fuel((1000.5, 2.457))
  with open(ds.LAST_DRIVE_FUEL_FILE, 'w') as f:
    f.write('{corrupt')
  os.utime(ds.LAST_DRIVE_FUEL_FILE, (os.path.getmtime(ds.LAST_DRIVE_FUEL_FILE) + 5,) * 2)
  w._maybe_reload_fuel()
  assert w._fuel is None
  os.remove(ds.LAST_DRIVE_FUEL_FILE)
  w._maybe_reload_fuel()
  assert w._fuel is None


def test_wrong_version_or_shape_is_none(ds):
  for text in ('{"version": 2, "drives": []}', '{"version": 1, "drives": 5}', '[]'):
    with open(ds.LAST_DRIVE_FUEL_FILE, 'w') as f:
      f.write(text)
    assert ds.read_fuel_file() is None
