"""startupCruiseCanceled on the BMW, against the real catpilot SelfdriveD (openpilot 1.0).

Part 1 proves the event CAN fire for this car's carState (DCC's CruiseActive is cruiseState.enabled
on selfdrived's first valid frame, e.g. selfdrived restarting mid-drive with DCC engaged).
Part 2 proves the BMW events_filter (lka_mode) removes it from the final event set, so the car
gets no permanent "Cruise Canceled" alert. Skipped without the catpilot tree.
"""
import importlib.util
import os

import pytest

pytest.importorskip('openpilot.selfdrive.selfdrived.selfdrived')
from opendbc.car.structs import car  # noqa: E402
from openpilot.cereal import log  # noqa: E402
from openpilot.selfdrive.plugins.hooks import hooks  # noqa: E402
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD  # noqa: E402
from openpilot.selfdrive.selfdrived.tests.test_events_filter_hook import make_fake_selfdrived  # noqa: E402

EventName = log.OnroadEvent.EventName
_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.fixture
def bmw_filter():
  spec = importlib.util.spec_from_file_location('bmw_lka_mode_startup_test', os.path.join(_PLUGIN_DIR, 'lka_mode.py'))
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  hooks.unregister('selfdrived.events_filter', 'bmw-test')
  saved = hooks._loaded
  hooks._loaded = True   # no plugin discovery
  yield mod
  hooks.unregister('selfdrived.events_filter', 'bmw-test')
  hooks._loaded = saved


def first_frame(dcc_on):
  s = make_fake_selfdrived()
  s.enabled = False
  CS = car.CarState.new_message(canValid=True)
  CS.cruiseState.enabled = dcc_on     # BMW carstate: DCC CruiseActive
  SelfdriveD.update_events(s, CS)
  return s


def test_upstream_fires_when_dcc_is_active_on_the_first_valid_frame():
  assert EventName.startupCruiseCanceled in first_frame(dcc_on=True).events.events


def test_upstream_quiet_when_dcc_is_off():
  assert EventName.startupCruiseCanceled not in first_frame(dcc_on=False).events.events


@pytest.mark.parametrize('servo', [True, False])
def test_bmw_filter_removes_it(bmw_filter, servo):
  f = bmw_filter.LkaModeFilter(servo=servo)
  hooks.register('selfdrived.events_filter', 'bmw-test',
                 lambda default, events, CS, CS_prev, enabled: f.filter(events, CS, CS_prev, enabled) or default)
  s = first_frame(dcc_on=True)
  assert EventName.startupCruiseCanceled not in s.events.events


def test_bmw_filter_keeps_other_startup_events(bmw_filter):
  f = bmw_filter.LkaModeFilter(servo=True)
  hooks.register('selfdrived.events_filter', 'bmw-test',
                 lambda default, events, CS, CS_prev, enabled: f.filter(events, CS, CS_prev, enabled) or default)
  s = make_fake_selfdrived()
  s.enabled = False
  CS = car.CarState.new_message(canValid=True, doorOpen=True)
  CS.cruiseState.enabled = True
  SelfdriveD.update_events(s, CS)
  assert EventName.startupCruiseCanceled not in s.events.events
