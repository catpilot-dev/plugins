"""selfdrived.not_running_filter callback: recording-only process failures must not block driving."""
import importlib
import json
import os
import sys
from unittest.mock import MagicMock

import pytest

_PLUGIN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)


@pytest.fixture
def rf(monkeypatch):
  for mod in ['openpilot', 'openpilot.common', 'openpilot.common.swaglog']:
    monkeypatch.setitem(sys.modules, mod, MagicMock())
  import recording_filter
  importlib.reload(recording_filter)
  return recording_filter


def test_recording_procs_closed_list(rf):
  assert rf.RECORDING_PROCS == frozenset({"loggerd", "encoderd", "deleter", "uploader"})


def test_filter_removes_recording_procs(rf):
  out = rf.on_not_running_filter(frozenset({"loggerd", "encoderd", "deleter", "uploader"}))
  assert out == frozenset()
  assert isinstance(out, frozenset)


def test_filter_keeps_driving_procs(rf):
  assert rf.on_not_running_filter(frozenset({"loggerd", "modeld"})) == frozenset({"modeld"})


def test_filter_empty_input(rf):
  assert rf.on_not_running_filter(frozenset()) == frozenset()
  rf.cloudlog.event.assert_not_called()


def test_logs_once_per_change(rf):
  rf.on_not_running_filter(frozenset({"loggerd"}))
  rf.on_not_running_filter(frozenset({"loggerd"}))
  rf.on_not_running_filter(frozenset({"loggerd", "modeld"}))   # suppressed set unchanged
  assert rf.cloudlog.event.call_count == 1
  rf.cloudlog.event.assert_called_with("c3_recording_filter", suppressed=["loggerd"])
  rf.on_not_running_filter(frozenset({"loggerd", "uploader"}))
  assert rf.cloudlog.event.call_count == 2
  rf.cloudlog.event.assert_called_with("c3_recording_filter", suppressed=["loggerd", "uploader"])
  rf.on_not_running_filter(frozenset({"modeld"}))              # suppressed set cleared: change
  assert rf.cloudlog.event.call_count == 3
  rf.cloudlog.event.assert_called_with("c3_recording_filter", suppressed=[])


def test_never_raises(rf):
  rf.cloudlog.event.side_effect = RuntimeError("boom")
  current = frozenset({"loggerd", "modeld"})
  assert rf.on_not_running_filter(current) is current


def test_never_raises_on_bad_input(rf):
  assert rf.on_not_running_filter(None) is None


def test_plugin_json_registers_hook():
  with open(os.path.join(_PLUGIN_DIR, 'plugin.json')) as f:
    manifest = json.load(f)
  assert manifest["hooks"]["selfdrived.not_running_filter"] == {
    "module": "recording_filter", "function": "on_not_running_filter", "priority": 50}
