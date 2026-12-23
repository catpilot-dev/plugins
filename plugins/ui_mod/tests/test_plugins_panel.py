"""Plugins panel: device_filter follows the real device type, as catpilot's check_compatibility does."""
import importlib.util
import os
import shutil
import sys
import types
from unittest.mock import MagicMock

import pytest

_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_PLUGINS = os.path.dirname(_DIR)


@pytest.fixture
def scan(monkeypatch, tmp_path):
  """scan(device) -> ids listed for the real c3_compat, ui_mod and bus_logger manifests on that device."""
  for pid in ('c3_compat', 'ui_mod', 'bus_logger'):
    (tmp_path / pid).mkdir()
    shutil.copy(os.path.join(_PLUGINS, pid, 'plugin.json'), tmp_path / pid)

  config = types.ModuleType('config')
  config.PLUGINS_RUNTIME_DIR, config.PLUGINS_REPO_DIR, config.OPENPILOT_DIR = str(tmp_path), '', ''
  widgets = types.ModuleType('openpilot.system.ui.widgets')
  widgets.Widget, widgets.DialogResult = object, MagicMock()
  hardware = types.ModuleType('openpilot.common.hardware')
  stubs = {'config': config, 'openpilot.system.ui.widgets': widgets, 'openpilot.common.hardware': hardware}
  for name in ('openpilot', 'openpilot.common', 'openpilot.system', 'openpilot.system.ui', 'openpilot.system.ui.lib',
               'openpilot.system.ui.lib.application', 'openpilot.system.ui.widgets.confirm_dialog',
               'openpilot.system.ui.widgets.list_view', 'openpilot.system.ui.widgets.scroller_tici'):
    stubs[name] = MagicMock()
  for name, mod in stubs.items():
    monkeypatch.setitem(sys.modules, name, mod)

  spec = importlib.util.spec_from_file_location('plugins_panel_under_test', os.path.join(_DIR, 'plugins_panel.py'))
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)

  def run(device):
    get = MagicMock(side_effect=device) if isinstance(device, Exception) else MagicMock(return_value=device)
    hardware.HARDWARE = types.SimpleNamespace(get_device_type=get)
    return {e.id for e in mod.PluginsLayout._scan_plugins(None)}

  return run


@pytest.mark.parametrize('device, listed', [
  ('tici', {'c3_compat', 'ui_mod', 'bus_logger'}),
  ('tizi', {'ui_mod', 'bus_logger'}),
  ('mici', {'bus_logger'}),
])
def test_device_filter(scan, device, listed):
  assert scan(device) == listed


def test_unknown_device_type_hides_nothing(scan):
  assert scan(RuntimeError('no hardware')) == {'c3_compat', 'ui_mod', 'bus_logger'}
