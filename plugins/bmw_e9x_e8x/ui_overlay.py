"""BMW engine data overlay: coolant temperature and fuel consumption on the onroad HUD.

Registered as a ui.render_overlay hook callback. Draws two stacked readings at the bottom-right
corner of the onroad HUD: coolant temperature (top) and instantaneous fuel consumption in L/100km
(bottom, written with the short unit "L": "6.2 L"; "-- L" below 5 km/h, without data, or when the
data is older than FUEL_STALE_S). Oil temperature is no longer shown here (the bmw_temps payload
still carries it for COD).

The block has a fixed width (template "88.8 L"), text right-aligned, so it and the fault-code
service icon (dtc_ui.py, drawn left of it) never move when the consumption value changes.

Data comes over the plugin bus: 'bmw_temps' (carstate.py, 0.2 Hz) and 'bmw_fuel' (carstate.py, 2 Hz).
The block appears once a bmw_temps message has been received.

Coolant colour thresholds match the COD dashboard:
  Blue (#3b82f6)   - cold (< 60 degC)
  Green (#22c55e)  - normal operating
  Yellow (#eab308) - warning (>= 95 degC)
  Red (#ef4444)    - critical (>= 105 degC)

on_ui_state_tick also feeds fuel_drive.DriveFuelTracker, which writes each drive's fuel to
.last_drive_fuel.json for the Home screen's Last Drive row.
"""
import os
import sys
import time
import raylib_nb as rl
from openpilot.system.ui.lib.application import FontWeight
from fonts import get_font, measure

_PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))

# Layout — positioned at bottom-right corner
FONT_SIZE = 64
LINE_HEIGHT = 72
RIGHT_MARGIN = 30
BOTTOM_MARGIN = 30

# COD dashboard colors
COLOR_COLD = rl.Color(59, 130, 246, 220)     # #3b82f6
COLOR_NORMAL = rl.Color(34, 197, 94, 220)    # #22c55e
COLOR_WARNING = rl.Color(234, 179, 8, 220)   # #eab308
COLOR_CRITICAL = rl.Color(239, 68, 68, 220)  # #ef4444

# Module-level state (lazy init)
_ui_state = None
_font = None
_temp_sub = None
_cached_coolant = None   # None until a bmw_temps message has been received (0 degC is real data)
_fuel_sub = None
_cached_fuel = None
_fuel_time = 0.0         # time.monotonic() when _cached_fuel was received

FUEL_STALE_S = 3.0
FUEL_TEMPLATE = "88.8 L"  # widest expected text: fixes the block width
FUEL_CAP_L100 = 99.9
COLOR_FUEL = rl.Color(255, 255, 255, 220)


def _ensure_init():
  global _ui_state, _font
  if _font is None:
    font = get_font(FontWeight.SEMI_BOLD)
    if font is None:
      return  # fonts not ready yet — retry next frame
    from openpilot.selfdrive.ui.ui_state import ui_state
    _ui_state = ui_state
    _font = font


def _is_enabled():
  try:
    with open(os.path.join(_PLUGIN_DIR, 'data', 'TemperatureOverlay')) as f:
      return f.read().strip() != '0'
  except (FileNotFoundError, OSError):
    return True  # default on


def _read_temps():
  """Coolant temperature (degC) from the plugin bus (cached), or None until a message was received."""
  global _temp_sub, _cached_coolant
  try:
    if _temp_sub is None:
      from openpilot.selfdrive.plugins.plugin_bus import PluginSub
      _temp_sub = PluginSub(['bmw_temps'])
    msg = _temp_sub.drain()
    if msg is not None:
      _, data = msg
      _cached_coolant = float(data.get('coolant', 0))
  except Exception:
    pass
  return _cached_coolant


def _read_fuel():
  """Latest bmw_fuel payload (cached), or None when none was received or it is older than FUEL_STALE_S."""
  global _fuel_sub, _cached_fuel, _fuel_time
  try:
    if _fuel_sub is None:
      from openpilot.selfdrive.plugins.plugin_bus import PluginSub
      _fuel_sub = PluginSub(['bmw_fuel'])
    msg = _fuel_sub.drain()
    if msg is not None:
      _, data = msg
      _cached_fuel = data
      _fuel_time = time.monotonic()
  except Exception:
    pass
  if _cached_fuel is None or time.monotonic() - _fuel_time > FUEL_STALE_S:
    return None
  return _cached_fuel


def fuel_text(payload):
  """Consumption text, L/100km with the short unit: "6.2 L", capped at "99.9 L"; "-- L" without a value."""
  l100 = payload.get('l100') if payload else None
  if l100 is None:
    return "-- L"
  return f"{min(l100, FUEL_CAP_L100):.1f} L"


def _coolant_color(temp):
  if temp >= 105:
    return COLOR_CRITICAL
  if temp >= 95:
    return COLOR_WARNING
  if temp >= 60:
    return COLOR_NORMAL
  return COLOR_COLD


def on_ui_state_tick(default, sm):
  """Hook callback: ui.state_tick (runs after _update_status each frame).
  LKA border shows the override grey (same as gasPressed while engaged) —
  UIStatus.OVERRIDE maps to the 0x89928D border in augmented_road_view."""
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
    if lka_active(ui_state):
      ui_state.status = UIStatus.OVERRIDE
  except Exception:
    pass
  _track_drive_fuel()
  return default


_fuel_tracker = None


def _track_drive_fuel():
  """Feed the last-drive fuel record (fuel_drive.py). Its own try/except: hooks.run aborts the chain
  when a callback raises, and this must never disturb the LKA status above."""
  global _fuel_tracker
  try:
    import fuel_drive   # plain lazy import: fuel_drive is not a hook module
    from openpilot.selfdrive.ui.ui_state import ui_state
    if _fuel_tracker is None:
      _fuel_tracker = fuel_drive.DriveFuelTracker()
    _fuel_tracker.tick(bool(ui_state.started), _read_fuel(), time.time())
  except Exception:
    pass


# bmw.values.BmwFlags.STEPPER_SERVO_CAN — the UI stays clear of the car interface.
STEPPER_SERVO_CAN = 1


def lka_active(ui_state):
  """LKA mode: openpilot engaged (lateral steering) while DCC is off — the
  driver owns gas/brake. Never without a servo. See lka_mode.py."""
  try:
    return bool(ui_state.engaged and not ui_state.sm['carState'].cruiseState.enabled
                and ui_state.CP is not None and ui_state.CP.flags & STEPPER_SERVO_CAN)
  except Exception:
    return False


def _draw_lka_badge(content_rect):
  """Green 'LKA' pill above the temperature block, right-aligned."""
  text = "LKA"
  size = measure(_font, text, FONT_SIZE)
  pad = 12
  x_right = int(content_rect.x + content_rect.width) - RIGHT_MARGIN
  # sits above the two engine-data lines plus their padding and a gap
  temps_h = LINE_HEIGHT * 2 + pad * 2
  y_top = int(content_rect.y + content_rect.height) - BOTTOM_MARGIN - temps_h - LINE_HEIGHT - pad * 2
  bg_rect = rl.Rectangle(x_right - size.x - pad, y_top - pad, size.x + pad * 2, size.y + pad * 2)
  rl.draw_rectangle_rounded(bg_rect, 0.3, 10, rl.Color(34, 197, 94, 90))
  rl.draw_text_ex(_font, text, rl.Vector2(x_right - size.x, y_top), FONT_SIZE, 0, rl.Color(255, 255, 255, 230))


def _draw_temps(content_rect):
  """Coolant / fuel-consumption block at the bottom-right. Returns its background rect (identical for
  every fuel value), or None when the overlay is off or no bmw_temps message has been received."""
  if not _is_enabled():
    return None

  coolant = _read_temps()
  if coolant is None:
    return None

  is_metric = _ui_state.is_metric
  unit = "°C" if is_metric else "°F"
  coolant_disp = coolant if is_metric else coolant * 9 / 5 + 32
  coolant_text = f"{coolant_disp:.0f}{unit}"
  fuel_str = fuel_text(_read_fuel())

  coolant_size = measure(_font, coolant_text, FONT_SIZE)
  fuel_size = measure(_font, fuel_str, FONT_SIZE)
  max_w = max(coolant_size.x, measure(_font, FUEL_TEMPLATE, FONT_SIZE).x)
  total_h = LINE_HEIGHT + fuel_size.y
  pad = 12

  x_right = int(content_rect.x + content_rect.width) - RIGHT_MARGIN
  y_top = int(content_rect.y + content_rect.height) - BOTTOM_MARGIN - total_h - pad * 2 + pad

  # 30% opacity black background
  bg_rect = rl.Rectangle(x_right - max_w - pad, y_top - pad, max_w + pad * 2, total_h + pad * 2)
  rl.draw_rectangle_rounded(bg_rect, 0.2, 10, rl.Color(0, 0, 0, 77))

  # Coolant temperature (top), fuel consumption below it, both right-aligned
  rl.draw_text_ex(_font, coolant_text, rl.Vector2(x_right - coolant_size.x, y_top), FONT_SIZE, 0, _coolant_color(coolant))
  rl.draw_text_ex(_font, fuel_str, rl.Vector2(x_right - fuel_size.x, y_top + LINE_HEIGHT), FONT_SIZE, 0, COLOR_FUEL)

  return bg_rect


def _dtc_ui_module():
  """The dtc_ui module instance the plugin registry loaded.

  The registry loads hook modules as `plugins.<plugin id>.<module>` (importlib spec, registered in
  sys.modules). A plain `import dtc_ui` would create a SECOND instance next to the one that owns the
  manifest's ui.pre_end_drawing callback: the open page and its state would live in the copy the
  hook never sees. So resolve the sibling by this module's own canonical prefix; the plain import
  is only the fallback for a standalone / test load (no package prefix)."""
  prefix = __name__.rpartition('.')[0]
  if prefix:
    module = sys.modules.get(f'{prefix}.dtc_ui')
    if module is not None:
      return module
  import dtc_ui
  return dtc_ui


def _draw_service_icon(content_rect, temps_rect):
  """Fault-code service icon left of the temperature block (dtc_ui.py). Never breaks the overlay."""
  try:
    _dtc_ui_module().draw(content_rect, temps_rect)
  except Exception:
    pass


def on_render_overlay(default, content_rect):
  """Hook callback for ui.render_overlay. Called each frame inside scissor mode."""
  _ensure_init()
  if _font is None:
    return None

  if lka_active(_ui_state):
    _draw_lka_badge(content_rect)

  temps_rect = _draw_temps(content_rect)
  _draw_service_icon(content_rect, temps_rect)  # every path: also with the engine data overlay off / no data
  return None
