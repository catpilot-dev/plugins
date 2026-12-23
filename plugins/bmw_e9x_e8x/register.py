"""BMW car interface registration — monkey-patches opendbc at plugin load time.

Injects BMW E82/E90 into opendbc's interfaces, fingerprints, and platforms
when the plugin is enabled. When disabled, BMW is not in the system.

This runs at module exec time (during registry.load_plugin), before card.py
starts fingerprinting. No opendbc fork needed — we mutate the dicts in-place.
"""
import os
import sys

# Ensure the plugin's bmw/ package is importable
_PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)


def _register_interfaces():
  """Monkey-patch BMW into opendbc's car interfaces system.

  Mutates interfaces/fingerprints/platforms dicts in-place at module load time.
  Since card.py holds a reference to the same dict objects, BMW becomes visible.
  """
  from bmw.interface import CarInterface
  from bmw.values import CAR

  # Patch interfaces dict
  try:
    from opendbc.car.car_helpers import interfaces
    interfaces[CAR.BMW_E82] = CarInterface
    interfaces[CAR.BMW_E90] = CarInterface
  except ImportError:
    pass

  # Patch global fingerprints
  try:
    from opendbc.car.fingerprints import _FINGERPRINTS, FW_VERSIONS as GLOBAL_FW
    from bmw.fingerprints import FINGERPRINTS as BMW_FP, FW_VERSIONS as BMW_FW
    _FINGERPRINTS.update({str(k): v for k, v in BMW_FP.items()})
    GLOBAL_FW.update({str(k): v for k, v in BMW_FW.items()})
  except (ImportError, AttributeError):
    pass

  # Patch fw_versions globals (FW_QUERY_CONFIGS, VERSIONS, MODEL_TO_BRAND, REQUESTS)
  try:
    from opendbc.car.fw_versions import FW_QUERY_CONFIGS, VERSIONS, MODEL_TO_BRAND, REQUESTS
    from bmw.fingerprints import FW_VERSIONS as BMW_FW
    from bmw.values import FW_QUERY_CONFIG as BMW_FW_CONFIG
    FW_QUERY_CONFIGS['bmw'] = BMW_FW_CONFIG
    VERSIONS['bmw'] = {str(k): v for k, v in BMW_FW.items()}
    for model in BMW_FW:
      MODEL_TO_BRAND[str(model)] = 'bmw'
    for r in BMW_FW_CONFIG.requests:
      REQUESTS.append(('bmw', BMW_FW_CONFIG, r))
  except (ImportError, AttributeError):
    pass

  # Patch get_torque_params to include BMW models
  try:
    import opendbc.car.interfaces as _intf
    _orig_get_torque = _intf.get_torque_params
    import tomllib
    with open(os.path.join(_PLUGIN_DIR, 'torque_params.toml'), 'rb') as f:
      toml = tomllib.load(f)
    legend = toml.pop('legend', ['LAT_ACCEL_FACTOR', 'MAX_LAT_ACCEL_MEASURED', 'FRICTION'])
    torque = {model: dict(zip(legend, vals)) for model, vals in toml.items()}
    def _patched_get_torque_params():
      params = _orig_get_torque()
      for model, values in torque.items():
        if model not in params:
          params[model] = values
      return params
    _intf.get_torque_params = _patched_get_torque_params
  except (ImportError, AttributeError):
    pass

  # Patch global platforms
  try:
    from opendbc.car.values import PLATFORMS
    PLATFORMS[str(CAR.BMW_E82)] = CAR.BMW_E82
    PLATFORMS[str(CAR.BMW_E90)] = CAR.BMW_E90
  except (ImportError, AttributeError):
    pass


# Run at module load time — triggered by registry.load_plugin() -> exec_module()
_register_interfaces()


def on_post_actuators(default, actuators, CS, long_plan):
  """Hook callback: inject vTarget from longitudinal planner into actuators.speed.

  long_plan.vTarget is the plan speed at action_t (longitudinalActuatorDelay
  + DT_MDL), time-aligned with long_plan.aTarget. Since openpilot 0.11.2 the
  MPC only follows leads and cruise is a separate aTarget candidate, so the
  planner publishes min(MPC speed at action_t, v_cruise, speed that aTarget's
  own slope reaches over action_t). Contract: vTarget never implies more
  acceleration than aTarget; it may imply more deceleration, because a set
  speed below vEgo (stalk, speedlimitd cap) is a destination, which is what the
  decel-side setpoint law wants. When a lead binds, vTarget and aTarget still
  come from the same MPC trajectory. Using vTarget (instead of speeds[0],
  which is the MPC's filtered initial state and can drift above v_ego after
  sustained +accel intent) keeps carcontroller's v_error gate consistent with
  the slope encoded in aTarget.
  """
  actuators.speed = long_plan.vTarget
  return None


# Set speed for an engagement that restores nothing (first of the drive, or memory off).
# openpilot 0.11.2 dropped the 105 km/h experimental-mode start (#39077) and starts at
# max(vEgo, 40 km/h); openpilot 1.0 makes that start a setting (InitialCruiseSpeedKph,
# default 40) which this hook deliberately overrides, since it runs right after stock's
# initialize_v_cruise. In its default mode speedlimitd replaces the set speed with its
# own MAX from the next tick on; without it, or without a limit from it, this ceiling
# stands and saves an adjustment every drive.
INITIAL_ENGAGE_KPH = 100
_CEILING_RANGE_KPH = (30, 145)


def on_cruise_initialized(result, v_cruise_helper, CS):
  """Hook callback: set the cruise ceiling right after an engagement.

  1. Cruise Ceiling Memory (param, default on): restore the last-adjusted ceiling
     within the same onroad session — stock resets it on every engagement for BMW
     because engagement is a state transition, not a resume button press.
  2. Otherwise, unless stock already restored the last speed (resume/accel button),
     start at INITIAL_ENGAGE_KPH or the current set speed, whichever is higher.
  """
  lo, hi = _CEILING_RANGE_KPH
  last = v_cruise_helper.v_cruise_kph_last
  last_valid = lo <= last <= hi

  if last_valid and _read_param('CruiseCeilingMemory') != '0':
    v = last
  elif last_valid and v_cruise_helper.v_cruise_kph == last:
    return result   # stock resumed the previous set speed
  else:
    v = max(INITIAL_ENGAGE_KPH, v_cruise_helper.v_cruise_kph)

  v_cruise_helper.v_cruise_kph = v
  v_cruise_helper.v_cruise_cluster_kph = v
  return result


def _read_param(key):
  try:
    with open(os.path.join(_PLUGIN_DIR, 'data', key)) as f:
      return f.read().strip()
  except (FileNotFoundError, OSError):
    return ''


def _write_param(key, value):
  data_dir = os.path.join(_PLUGIN_DIR, 'data')
  os.makedirs(data_dir, exist_ok=True)
  with open(os.path.join(data_dir, key), 'w') as f:
    f.write(value)


def _damping_level():
  """Selector level 0..3 from data/LateralDamping; anything else (absent, unparsable, out of range) is 0 = Off.
  Same parse as bmw/latcontroller.py, which reads the file at each engagement."""
  try:
    level = int(_read_param('LateralDamping'))
  except ValueError:
    return 0
  return level if 0 <= level <= 3 else 0


def _on_dtc_toggle(state):
  """Fault Code Scan toggle. Off also deletes a queued clear request (no hidden clear can fire later)."""
  _write_param('DtcScan', '1' if state else '0')
  if not state:
    try:
      os.unlink(os.path.join(_PLUGIN_DIR, 'data', 'dtc_clear_request.json'))
    except OSError:
      pass


# K-CAN on panda bus 2: pandad (catpilot) reads this persistent param once at start and keeps CAN2
# at that speed (kbit/s). Absent = stock 500. Written/removed here, takes effect after a reboot.
_KCAN_KEY = 'CanSpeedBus2Kbps'
_KCAN_SPEED = '100'
KCAN_CONFIRM_TEXT = (
  "Only with K-CAN wired to CAN2 on a harness without a CAN2 relay bridge "
  "(harness box with relay pins 3/7 lifted and R7 removed, or a direct USB-C breakout). "
  "On an unmodified harness box CAN2 is bridged to PT-CAN and this disturbs PT-CAN. "
  "Takes effect after a reboot."
)
_kcan_item = None   # the ListItem, so a cancelled confirmation can flip the switch back


def _kcan_state():
  """True/False from the param (any non-empty value = pandad changes bus 2); None when this catpilot
  has no such key (UnknownKeyName) or Params cannot be used, so the row is left out."""
  try:
    from openpilot.common.params import Params
    value = Params().get(_KCAN_KEY)
  except Exception:
    return None
  if isinstance(value, bytes):
    value = value.decode('utf-8', 'replace')
  return bool(value and str(value).strip())


def _kcan_revert(state=False):
  """Put the switch back to `state` (the value the param still has)."""
  item = _kcan_item
  if item is not None:
    try:
      item.action_item.set_state(state)
    except Exception:
      pass


def _on_kcan_dialog_result(result):
  from openpilot.system.ui.widgets import DialogResult
  if result != DialogResult.CONFIRM:
    _kcan_revert()
    return
  try:
    from openpilot.common.params import Params
    Params().put(_KCAN_KEY, _KCAN_SPEED)
  except Exception:
    _kcan_revert()   # nothing was written: do not leave the switch showing ON


def _on_kcan_toggle(state):
  """K-CAN on CAN2 toggle. ON asks for confirmation first (nothing is written until Enable);
  OFF deletes the key (never writes 500 or 0: absent = stock)."""
  if state:
    try:
      from openpilot.system.ui.lib.application import gui_app
      from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
      gui_app.push_widget(ConfirmDialog(KCAN_CONFIRM_TEXT, "Enable", callback=_on_kcan_dialog_result))
    except Exception:
      _kcan_revert()
    return
  try:
    from openpilot.common.params import Params
    Params().remove(_KCAN_KEY)
  except Exception:
    _kcan_revert(True)   # the key (and 100 kbit/s) stays: do not leave the switch showing OFF


def on_vehicle_settings(items, CP):
  """Hook callback: populate the Driving panel with BMW-specific toggles."""
  if CP.brand != 'bmw':
    return items

  from openpilot.system.ui.widgets.list_view import toggle_item, multiple_button_item

  items.append(toggle_item(
    "Auto Lane Change",
    "Start the lane change by itself after three blinks, from 50 km/h. The car does not check the next lane: look before you signal. "
    "To cancel before it starts, push the stalk the other way or brake. After that, only steering stops it.",
    _read_param('AutoLaneChange') == '1',
    callback=lambda state: _write_param('AutoLaneChange', '1' if state else '0'),
  ))

  items.append(toggle_item(
    "Engine Data Overlay",
    "Show coolant temperature and fuel consumption at the bottom-right corner of the onroad HUD.",
    _read_param('TemperatureOverlay') != '0',
    callback=lambda state: _write_param('TemperatureOverlay', '1' if state else '0'),
  ))

  items.append(toggle_item(
    "Fault Code Scan",
    "Read BMW fault codes from the engine, fuel pump, gearbox and DSC modules at each ignition-on and show a service icon. Clear is applied at the next ignition-on.",
    _read_param('DtcScan') == '1',
    callback=_on_dtc_toggle,
  ))

  kcan = _kcan_state()
  if kcan is not None:
    global _kcan_item
    _kcan_item = toggle_item(
      "K-CAN on CAN2",
      "Run CAN2 at 100 kbit/s when K-CAN (BMW body bus) is wired to CAN2 on a harness without a CAN2 relay bridge "
      "(modified harness box or direct USB-C breakout). Leave off on a stock harness box. "
      "Takes effect after a reboot.",
      kcan,
      callback=_on_kcan_toggle,
    )
    items.append(_kcan_item)

  items.append(multiple_button_item(
    "Lateral Damping",
    "Damps the steering swing in mild curves (rate feedback on the wheel motion). Off is the stock behaviour; "
    "Medium is the recommended first step. Takes effect at the next engagement.",
    buttons=["Off", "Low", "Medium", "High"],
    button_width=200,
    selected_index=_damping_level(),
    callback=lambda index: _write_param('LateralDamping', str(int(index))),
  ))

  items.append(toggle_item(
    "Resume Button Repurposed",
    "Short press: resume (cruise off) or switch speedlimitd between speed-limit and manual mode (cruise on). Long press: cycle driving Personality.",
    initial_state=True,
    enabled=False,
  ))

  return items


def on_health_check(acc, **kwargs):
  try:
    from opendbc.car.car_helpers import interfaces
    from bmw.values import CAR
    registered = CAR.BMW_E90 in interfaces or str(CAR.BMW_E90) in interfaces
  except Exception:
    registered = False
  result = {"status": "ok" if registered else "warning", "interfaces_registered": registered}
  if not registered:
    result["warnings"] = ["BMW interfaces not registered in opendbc"]
  return {**acc, "bmw-e9x-e8x": result}
