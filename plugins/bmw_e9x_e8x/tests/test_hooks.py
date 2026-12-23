"""Tests for BMW plugin hook handlers — interface registration, cruise ceiling."""
import os
import sys
import pytest
from unittest.mock import MagicMock
from types import SimpleNamespace

# Add plugin dir to path so register module is importable
_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

from test_helpers import install_all_mocks


@pytest.fixture(autouse=True)
def mock_deps(monkeypatch):
  """Mock opendbc/cereal imports for standalone testing."""
  install_all_mocks(monkeypatch)


@pytest.fixture
def param_dir(tmp_path, monkeypatch):
  """Set up a temp data dir for plugin params."""
  import register
  data_dir = tmp_path / 'data'
  data_dir.mkdir()
  monkeypatch.setattr(register, '_PLUGIN_DIR', str(tmp_path))
  return data_dir


# ============================================================
# Interface Registration (opendbc patching)
# ============================================================

class TestRegisterInterfaces:
  def test_patches_interfaces_at_load(self, mock_deps):
    """_register_interfaces runs at module load and patches car_helpers.interfaces."""
    from opendbc.car.car_helpers import interfaces
    import importlib
    import register
    importlib.reload(register)
    assert any('E82' in str(k) for k in interfaces)
    assert any('E90' in str(k) for k in interfaces)

  def test_preserves_existing_interfaces(self, mock_deps):
    from opendbc.car.car_helpers import interfaces
    mock_iface = MagicMock()
    interfaces['HONDA_CIVIC'] = mock_iface
    import importlib
    import register
    importlib.reload(register)
    assert interfaces['HONDA_CIVIC'] is mock_iface

  def test_patches_torque_params(self, mock_deps):
    import importlib
    import opendbc.car.interfaces as _intf
    original_params = {'HONDA_CIVIC': {'LAT_ACCEL_FACTOR': 1.0}}
    _intf.get_torque_params = lambda: dict(original_params)

    import register
    importlib.reload(register)

    patched_params = _intf.get_torque_params()
    assert 'HONDA_CIVIC' in patched_params
    bmw_keys = [k for k in patched_params if 'BMW' in k.upper()]
    assert len(bmw_keys) >= 1

  def test_torque_params_toml_exists(self):
    """torque_params.toml exists and is parseable."""
    import tomllib
    toml_path = os.path.join(_PLUGIN_DIR, 'torque_params.toml')
    assert os.path.exists(toml_path)
    with open(toml_path, 'rb') as f:
      data = tomllib.load(f)
    assert 'legend' in data
    assert any('BMW' in k.upper() for k in data if k != 'legend')


# ============================================================
# Lateral controller module (split out of register.py 2026-07-03)
# ============================================================

class TestLateralControllerModule:
  def test_module_exposes_hook(self, mock_deps):
    """bmw/latcontroller.py loads the way the registry loads it (file-level, and exposes the hook target
    canonical name) and exposes the hook plugin.json points at."""
    import importlib.util
    path = os.path.join(_PLUGIN_DIR, 'bmw', 'latcontroller.py')
    spec = importlib.util.spec_from_file_location('plugins.bmw_e9x_e8x.bmw.latcontroller', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert callable(mod.on_lat_controller_init)

  def test_plugin_json_points_at_module(self):
    import json
    with open(os.path.join(_PLUGIN_DIR, 'plugin.json')) as f:
      hooks = json.load(f)['hooks']
    lat = hooks['controls.lat_controller_init']
    assert lat['module'] == 'bmw.latcontroller'
    assert lat['function'] == 'on_lat_controller_init'


# ============================================================
# ISO accel/jerk cancel guard — REMOVED 2026-07-28 (lateral never gives up in
# a turn; a_y is bounded at the system level by speedlimitd's curve-speed
# capping); there is no accel guard or cancel machinery here. The no-cancel
# behaviour is covered by tests/test_latcontroller.py.
# ============================================================


# ============================================================
# Cruise Ceiling Memory
# ============================================================

class TestCruiseCeilingMemory:
  def test_restores_last_cruise(self, param_dir):
    import register
    helper = SimpleNamespace(v_cruise_kph=105, v_cruise_kph_last=80, v_cruise_cluster_kph=105)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 80
    assert helper.v_cruise_cluster_kph == 80

  def test_no_restore_on_first_engage(self, param_dir):
    import register
    helper = SimpleNamespace(v_cruise_kph=105, v_cruise_kph_last=0, v_cruise_cluster_kph=105)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 105

  def test_disabled_by_param(self, param_dir):
    (param_dir / 'CruiseCeilingMemory').write_text('0')
    import register
    helper = SimpleNamespace(v_cruise_kph=105, v_cruise_kph_last=80, v_cruise_cluster_kph=105)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 105

  def test_enabled_by_param(self, param_dir):
    (param_dir / 'CruiseCeilingMemory').write_text('1')
    import register
    helper = SimpleNamespace(v_cruise_kph=105, v_cruise_kph_last=80, v_cruise_cluster_kph=105)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 80

  def test_enabled_by_default_no_file(self, param_dir):
    """Default enabled when param file doesn't exist."""
    import register
    helper = SimpleNamespace(v_cruise_kph=105, v_cruise_kph_last=80, v_cruise_cluster_kph=105)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 80


class TestInitialEngageSpeed:
  """Engagements that restore nothing start at 100 km/h (or the current speed if higher).
  openpilot 0.11.2 dropped the 105 km/h experimental-mode start (#39077) and starts at
  max(vEgo, 40 km/h); speedlimitd caps the speed from vision anyway."""

  def test_first_engage_slow_starts_at_100(self, param_dir):
    import register
    helper = SimpleNamespace(v_cruise_kph=40, v_cruise_kph_last=255, v_cruise_cluster_kph=40)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 100
    assert helper.v_cruise_cluster_kph == 100

  def test_first_engage_faster_than_100_keeps_current_speed(self, param_dir):
    import register
    helper = SimpleNamespace(v_cruise_kph=115, v_cruise_kph_last=255, v_cruise_cluster_kph=115)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 115

  def test_memory_off_reengage_starts_at_100(self, param_dir):
    (param_dir / 'CruiseCeilingMemory').write_text('0')
    import register
    helper = SimpleNamespace(v_cruise_kph=40, v_cruise_kph_last=80, v_cruise_cluster_kph=40)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 100

  def test_memory_off_resume_button_keeps_stock_restore(self, param_dir):
    """Stock already restored the last set speed (resume/accel button): leave it."""
    (param_dir / 'CruiseCeilingMemory').write_text('0')
    import register
    helper = SimpleNamespace(v_cruise_kph=80, v_cruise_kph_last=80, v_cruise_cluster_kph=80)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 80

  def test_memory_restore_wins_over_initial(self, param_dir):
    import register
    helper = SimpleNamespace(v_cruise_kph=40, v_cruise_kph_last=70, v_cruise_cluster_kph=40)
    register.on_cruise_initialized(None, helper, None)
    assert helper.v_cruise_kph == 70


# ============================================================
# Vehicle Settings (ui.vehicle_settings hook)
# ============================================================

class FakeAction:
  """Stand-in for ToggleAction: only the state setter/getter the K-CAN toggle uses."""
  def __init__(self, state):
    self.state = state
    self.set_state_calls = []

  def set_state(self, state):
    self.state = state
    self.set_state_calls.append(state)

  def get_state(self):
    return self.state


class FakeDialog:
  def __init__(self, text, confirm_text, cancel_text=None, rich=False, callback=None):
    self.text, self.confirm_text, self.callback = text, confirm_text, callback


@pytest.fixture
def fake_params(monkeypatch):
  """`openpilot.common.params` stub: a dict-backed Params. `env.unknown = True` makes every access
  raise UnknownKeyName (a catpilot that predates CanSpeedBus2Kbps). Also stubs gui_app + ConfirmDialog."""
  class UnknownKeyName(Exception):
    pass

  env = SimpleNamespace(store={}, unknown=False, puts=[], removes=[], pushed=[], UnknownKeyName=UnknownKeyName,
                        dres=SimpleNamespace(CONFIRM='CONFIRM', CANCEL='CANCEL'))

  class Params:
    def get(self, key, *a, **k):
      if env.unknown:
        raise UnknownKeyName(key)
      return env.store.get(key)

    def put(self, key, value, *a, **k):
      if env.unknown:
        raise UnknownKeyName(key)
      env.puts.append((key, value))
      env.store[key] = value

    def remove(self, key):
      if env.unknown:
        raise UnknownKeyName(key)
      env.removes.append(key)
      env.store.pop(key, None)

  app = SimpleNamespace(push_widget=lambda w: env.pushed.append(w))
  mods = {
    'openpilot.common': MagicMock(),
    'openpilot.common.params': SimpleNamespace(Params=Params, UnknownKeyName=UnknownKeyName),
    'openpilot.system': MagicMock(), 'openpilot.system.ui': MagicMock(), 'openpilot.system.ui.lib': MagicMock(),
    'openpilot.system.ui.lib.application': SimpleNamespace(gui_app=app),
    'openpilot.system.ui.widgets': SimpleNamespace(DialogResult=env.dres),
    'openpilot.system.ui.widgets.confirm_dialog': SimpleNamespace(ConfirmDialog=FakeDialog),
  }
  for k, v in mods.items():
    monkeypatch.setitem(sys.modules, k, v)
  return env


class TestVehicleSettingsRows:
  """The Driving-panel rows this plugin contributes (ui.vehicle_settings)."""

  @pytest.fixture(autouse=True)
  def _fake_params(self, fake_params):
    self.params = fake_params

  def _rows(self, monkeypatch, param_dir):
    import register

    def fake_toggle_item(title, description, initial_state=False, callback=None, enabled=True):
      return SimpleNamespace(title=title, description=description,
                             initial_state=initial_state, callback=callback,
                             enabled=enabled, action_item=FakeAction(initial_state))

    def fake_multiple_button_item(title, description, buttons, selected_index, button_width=0, callback=None, icon=""):
      return SimpleNamespace(title=title, description=description, buttons=buttons,
                             initial_state=selected_index, callback=callback)

    lv = MagicMock()
    lv.toggle_item = fake_toggle_item
    lv.multiple_button_item = fake_multiple_button_item
    monkeypatch.setitem(sys.modules, 'openpilot.system.ui.widgets.list_view', lv)
    return register.on_vehicle_settings([], SimpleNamespace(brand='bmw'))

  def test_exact_row_set(self, mock_deps, monkeypatch, param_dir):
    """Retirement pin (2026-08-14): the 2-degree steering-push toggle failed
    its route-3f4 A/B and was deleted with the feature. Pinned as an EXACT
    row list rather than a not-in check so the retired row cannot return
    under any title.

    'Stall Breakaway' (2026-08-15) was retired the same way on 2026-10-23:
    its shadow trips on routes 4ee-4f7 were ordinary turn-ins.

    'Curve Integrator' (2026-11-08) was retired on 2026-11-09: it doubled
    straight sway on route 531, and the 1.5 straight gain matched its curve
    gain without it.

    'Slope Compensation' (2026-10-19, default off) was retired on 2026-11-11:
    the curve feed-forward and the 1.5 straight gain left it nothing to do.
    All retired titles stay pinned out below."""
    titles = [r.title for r in self._rows(monkeypatch, param_dir)]
    assert titles == ['Auto Lane Change', 'Engine Data Overlay', 'Fault Code Scan', 'K-CAN on CAN2', 'Lateral Damping',
                      'Resume Button Repurposed']
    assert 'Steering Push Budget' not in titles
    assert 'Stall Breakaway' not in titles
    assert 'Curve Integrator' not in titles
    assert 'Slope Compensation' not in titles

  def test_non_bmw_gets_no_rows(self, mock_deps, monkeypatch, param_dir):
    import register
    items = register.on_vehicle_settings([], SimpleNamespace(brand='toyota'))
    assert items == []

  def _row(self, monkeypatch, param_dir, title):
    rows = [r for r in self._rows(monkeypatch, param_dir) if r.title == title]
    assert len(rows) == 1
    return rows[0]

  def test_temperature_overlay_row_reflects_the_param(self, mock_deps, monkeypatch, param_dir):
    """Default-ON polarity (`!= '0'`): absent file and '1' both read as on,
    only an explicit '0' reads as off."""
    assert self._row(monkeypatch, param_dir, 'Engine Data Overlay').initial_state is True
    (param_dir / 'TemperatureOverlay').write_text('0')
    assert self._row(monkeypatch, param_dir, 'Engine Data Overlay').initial_state is False
    (param_dir / 'TemperatureOverlay').write_text('1')
    assert self._row(monkeypatch, param_dir, 'Engine Data Overlay').initial_state is True

  def test_toggle_title_engine_data_overlay(self, mock_deps, monkeypatch, param_dir):
    """Driving-panel toggle renamed (user 2026-12-21); the param key stays TemperatureOverlay."""
    titles = [r.title for r in self._rows(monkeypatch, param_dir)]
    assert 'Engine Data Overlay' in titles and 'Temperature Overlay' not in titles
    row = self._row(monkeypatch, param_dir, 'Engine Data Overlay')
    assert 'fuel consumption' in row.description
    import json
    manifest = json.load(open(os.path.join(_PLUGIN_DIR, 'plugin.json')))
    assert 'fuel consumption' in manifest['params']['TemperatureOverlay']['description']

  def test_auto_lane_change_toggle_default_off(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'Auto Lane Change')
    assert row.initial_state is False  # absent file = off
    assert row.description == (
      "Start the lane change by itself after three blinks, from 50 km/h. The car does not check the next lane: look before you signal. "
      "To cancel before it starts, push the stalk the other way or brake. After that, only steering stops it.")
    row.callback(True)
    assert (param_dir / 'AutoLaneChange').read_text() == '1'
    assert self._row(monkeypatch, param_dir, 'Auto Lane Change').initial_state is True
    row.callback(False)
    assert (param_dir / 'AutoLaneChange').read_text() == '0'
    for other in ('yes', '', 'True'):  # anything but '1' is off, as in auto_lane_change.py
      (param_dir / 'AutoLaneChange').write_text(other)
      assert self._row(monkeypatch, param_dir, 'Auto Lane Change').initial_state is False

  def test_auto_lane_change_toggle_and_hook_use_the_same_file(self, mock_deps, monkeypatch, param_dir):
    import auto_lane_change as alc
    monkeypatch.setattr(alc, '_PLUGIN_DIR', str(param_dir.parent))
    row = self._row(monkeypatch, param_dir, 'Auto Lane Change')
    for state in (True, False):
      row.callback(state)
      assert alc._read_enabled() is state

  def test_vehicle_settings_has_fault_code_scan_toggle_default_off(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'Fault Code Scan')
    assert row.initial_state is False  # absent file = off
    assert 'ignition-on' in row.description and 'Clear is applied at the next ignition-on' in row.description
    assert 'all modules' not in row.description and 'engine' in row.description and 'DSC' in row.description
    row.callback(True)
    assert (param_dir / 'DtcScan').read_text() == '1'
    assert self._row(monkeypatch, param_dir, 'Fault Code Scan').initial_state is True
    (param_dir / 'DtcScan').write_text('yes')  # anything but '1' is off
    assert self._row(monkeypatch, param_dir, 'Fault Code Scan').initial_state is False
    # toggling off deletes a queued clear, so no hidden clear can fire later
    (param_dir / 'dtc_clear_request.json').write_text('{"modules": [{"addr": 41, "codes": ["5E20"]}]}')
    row.callback(False)
    assert (param_dir / 'DtcScan').read_text() == '0'
    assert not (param_dir / 'dtc_clear_request.json').exists()

  def test_fault_code_scan_off_without_queued_request_is_fine(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'Fault Code Scan')
    row.callback(False)
    assert (param_dir / 'DtcScan').read_text() == '0'

  def test_fault_code_scan_on_keeps_a_queued_request(self, mock_deps, monkeypatch, param_dir):
    (param_dir / 'dtc_clear_request.json').write_text('{"modules": []}')
    self._row(monkeypatch, param_dir, 'Fault Code Scan').callback(True)
    assert (param_dir / 'dtc_clear_request.json').exists()

  # ---- K-CAN on CAN2 (CanSpeedBus2Kbps) ----

  def test_kcan_row_is_after_fault_code_scan_default_off(self, mock_deps, monkeypatch, param_dir):
    titles = [r.title for r in self._rows(monkeypatch, param_dir)]
    assert titles.index('K-CAN on CAN2') == titles.index('Fault Code Scan') + 1
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    assert row.initial_state is False  # param absent = off
    assert 'reboot' in row.description

  def test_kcan_initial_state_reflects_the_param(self, mock_deps, monkeypatch, param_dir):
    for stored, want in (('100', True), (b'100', True), ('250', True), (None, False), ('', False), (b'', False)):
      self.params.store['CanSpeedBus2Kbps'] = stored
      assert self._row(monkeypatch, param_dir, 'K-CAN on CAN2').initial_state is want, stored

  def test_kcan_on_opens_a_confirm_dialog_and_writes_nothing_yet(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    row.callback(True)
    assert len(self.params.pushed) == 1
    dialog = self.params.pushed[0]
    assert isinstance(dialog, FakeDialog) and dialog.confirm_text == 'Enable'
    for needle in ('K-CAN wired to CAN2', 'without a CAN2 relay bridge', 'relay pins 3/7 lifted and R7 removed',
                   'direct USB-C breakout', 'unmodified harness box', 'bridged to PT-CAN', 'disturbs PT-CAN', 'reboot'):
      assert needle in dialog.text, needle
    assert self.params.puts == [] and self.params.removes == []

  def test_kcan_confirm_writes_100(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    row.callback(True)
    self.params.pushed[0].callback(self.params.dres.CONFIRM)
    assert self.params.puts == [('CanSpeedBus2Kbps', '100')]
    assert self.params.removes == []
    assert row.action_item.set_state_calls == []  # the switch stays on
    assert self._row(monkeypatch, param_dir, 'K-CAN on CAN2').initial_state is True

  def test_kcan_cancel_reverts_the_switch_and_writes_nothing(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    row.action_item.state = True  # the Toggle widget already flipped before calling back
    row.callback(True)
    self.params.pushed[0].callback(self.params.dres.CANCEL)
    assert self.params.puts == [] and self.params.removes == []
    assert row.action_item.set_state_calls == [False] and row.action_item.state is False

  def test_kcan_confirm_write_failure_reverts_the_switch(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    row.callback(True)
    self.params.unknown = True  # the write raises
    self.params.pushed[0].callback(self.params.dres.CONFIRM)
    assert row.action_item.set_state_calls == [False]

  def test_kcan_off_removes_the_key_without_a_dialog(self, mock_deps, monkeypatch, param_dir):
    self.params.store['CanSpeedBus2Kbps'] = '100'
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    row.callback(False)
    assert self.params.removes == ['CanSpeedBus2Kbps']
    assert self.params.puts == [] and self.params.pushed == []  # never "500" or "0"
    assert 'CanSpeedBus2Kbps' not in self.params.store

  def test_kcan_off_with_unknown_key_does_not_raise(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    self.params.unknown = True
    row.callback(False)  # must not raise

  def test_kcan_off_remove_failure_reverts_the_switch_to_on(self, mock_deps, monkeypatch, param_dir):
    """Params().remove failing leaves the key (and 100 kbit/s): the switch must go back to ON."""
    self.params.store['CanSpeedBus2Kbps'] = '100'
    row = self._row(monkeypatch, param_dir, 'K-CAN on CAN2')
    row.action_item.state = False  # the Toggle widget already flipped before calling back
    self.params.unknown = True  # remove raises
    row.callback(False)
    assert row.action_item.set_state_calls == [True] and row.action_item.state is True
    assert self.params.store['CanSpeedBus2Kbps'] == '100'

  def test_unknown_key_hides_row(self, mock_deps, monkeypatch, param_dir):
    """catpilot without CanSpeedBus2Kbps: no K-CAN row, nothing raises, the other vehicle rows stay."""
    self.params.unknown = True
    titles = [r.title for r in self._rows(monkeypatch, param_dir)]
    assert titles == ['Auto Lane Change', 'Engine Data Overlay', 'Fault Code Scan', 'Lateral Damping', 'Resume Button Repurposed']

  def test_params_unimportable_hides_row(self, mock_deps, monkeypatch, param_dir):
    monkeypatch.setitem(sys.modules, 'openpilot.common.params', None)  # import raises ImportError
    titles = [r.title for r in self._rows(monkeypatch, param_dir)]
    assert 'K-CAN on CAN2' not in titles and 'Fault Code Scan' in titles

  def test_lateral_damping_is_a_four_step_selector_defaulting_to_off(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'Lateral Damping')
    assert row.buttons == ['Off', 'Low', 'Medium', 'High']
    assert row.initial_state == 0

  def test_lateral_damping_selection_follows_the_file_and_garbage_is_off(self, mock_deps, monkeypatch, param_dir):
    for v, want in (('0', 0), ('1', 1), ('2', 2), ('3', 3), ('4', 0), ('-1', 0), ('abc', 0), ('', 0), ('1.5', 0)):
      (param_dir / 'LateralDamping').write_text(v)
      assert self._row(monkeypatch, param_dir, 'Lateral Damping').initial_state == want, v

  def test_lateral_damping_callback_writes_the_level_the_controller_reads(self, mock_deps, monkeypatch, param_dir):
    row = self._row(monkeypatch, param_dir, 'Lateral Damping')
    for idx in (2, 3, 1, 0):
      row.callback(idx)
      assert (param_dir / 'LateralDamping').read_text() == str(idx)

  def test_toggle_callback_persists_via_write_param(self, mock_deps, monkeypatch, param_dir):
    """`_write_param` is the only persistence path this plugin's panel has —
    it creates the data dir and writes the file that `_read_param` (and the
    plugin's own consumers) later read. A no-op `_write_param` leaves the row
    working in the UI and silently loses every setting at restart, so pin the
    round trip through a real callback: flip it, read the FILE back, and
    confirm the rebuilt row reflects it."""
    row = self._row(monkeypatch, param_dir, 'Engine Data Overlay')

    row.callback(False)
    assert (param_dir / 'TemperatureOverlay').read_text() == '0'
    assert self._row(monkeypatch, param_dir, 'Engine Data Overlay').initial_state is False

    row.callback(True)
    assert (param_dir / 'TemperatureOverlay').read_text() == '1'
    assert self._row(monkeypatch, param_dir, 'Engine Data Overlay').initial_state is True

  def test_write_param_creates_a_missing_data_dir(self, mock_deps, monkeypatch, tmp_path):
    """`_write_param` does `os.makedirs(..., exist_ok=True)` — on a fresh
    install /data/plugins/<id>/data does not exist yet, and without that the
    first toggle would raise instead of persisting."""
    import register
    monkeypatch.setattr(register, '_PLUGIN_DIR', str(tmp_path))
    assert not (tmp_path / 'data').exists()
    register._write_param('TemperatureOverlay', '0')
    assert (tmp_path / 'data' / 'TemperatureOverlay').read_text() == '0'
    assert register._read_param('TemperatureOverlay') == '0'

  def test_state_tick_hook_targets_existing_function(self):
    """Originally a retirement pin (2026-08-14) asserting `ui.state_tick` was
    gone with the steering-push hot toggle. The hook returned 2026-08-16 for
    the LKA override-grey border, now in ui_overlay — the hazard the pin
    guarded (a manifest entry pointing at a missing function breaks plugin
    load) is asserted directly instead: the entry must target a function that
    exists, and the retired register-module handler must stay gone."""
    import json as _json
    import register
    with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                           'plugin.json')) as f:
      manifest = _json.load(f)
    entry = manifest['hooks']['ui.state_tick']
    assert entry['module'] == 'ui_overlay'
    assert entry['function'] == 'on_ui_state_tick'
    ov_src = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               'ui_overlay.py')).read()
    assert 'def on_ui_state_tick(' in ov_src
    assert not hasattr(register, 'on_ui_state_tick')
