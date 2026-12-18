"""MAX block overlay — the allowable maximum speed with its source label.

The stock MAX box (hud_renderer) shows the set speed. With speedlimitd running,
the daemon publishes the MAX it wants shown in `speedLimitState` (maxKph, maxLabel,
mode); this module:
  - ui.hud_set_speed_override: puts maxKph in the stock box (cruise set only).
  - ui.render_overlay: draws the source label (OSM / VISION / CURVE / MANUAL)
    centred just under the box, and turns a tap on the box into a mode switch
    (speedlimitd <-> manual) on plugin-bus topic `speedlimit_mode_cmd_ui`.

Without active longitudinal control (cruise not set, disengaged, or BMW LKA mode:
openpilot steers, the driver owns speed) MAX carries no information: the box shows the
stock "-", no label, no tap (the mode cannot be switched there: RESUME is a plain resume on BMW in LKA / disengaged; the chosen mode persists). State older than STATE_MAX_AGE_S
(or missing) likewise shows the stock block, no label, and ignores taps. All UI imports are lazy (inside the hooks).
"""
import time

# Stock MAX box geometry (mirrors hud_renderer.UIConfig / _draw_set_speed, rebase/v1.0)
_MAX_X_OFFSET = 60
_MAX_Y_OFFSET = 45
_MAX_WIDTH_METRIC = 200
_MAX_WIDTH_IMPERIAL = 172
_MAX_HEIGHT = 204

LABEL_FONT_SIZE = 36
LABEL_GAP = 10            # box bottom to label top
STATE_MAX_AGE_S = 1.0     # one max-age for speedLimitState, same as every consumer
KPH_TO_MPH = 0.621371

# Module-level state (initialised lazily on the first frame)
rl = None
gui_app = None
get_font = None
measure = None
ui_state = None
_font_bold = None
_font_medium = None

_sl_sub = None
_state = None             # newest speedLimitState dict
_state_t = 0.0            # monotonic receipt time
_cruise_set_frame = False  # the stock hook ran this frame => cruise is set
_tap_pub = None


def _ensure_init():
  """Lazy init — imports deferred until the first hook call that draws."""
  global rl, gui_app, get_font, measure, _font_bold, _font_medium, ui_state
  if _font_bold is None:
    import raylib_nb as _rl
    from openpilot.system.ui.lib.application import gui_app as _gui_app, FontWeight
    from fonts import get_font as _get_font, measure as _measure
    font_bold = _get_font(FontWeight.BOLD)
    if font_bold is None:
      return  # fonts not ready yet — retry next frame
    from openpilot.selfdrive.ui.ui_state import ui_state as _ui_state
    rl, gui_app, get_font, measure, ui_state = _rl, _gui_app, _get_font, _measure, _ui_state
    _font_bold = font_bold
    _font_medium = _get_font(FontWeight.MEDIUM)
    _ensure_tap_pub()  # create PUB socket early so the ZMQ handshake completes before the first tap


def _ensure_tap_pub():
  """Create the mode-command publisher eagerly (avoids slow-joiner loss on the first tap).
  This process is the only publisher on speedlimit_mode_cmd_ui."""
  global _tap_pub
  if _tap_pub is None:
    try:
      from openpilot.selfdrive.plugins.plugin_bus import PluginPub
      _tap_pub = PluginPub('speedlimit_mode_cmd_ui')
    except Exception:
      pass


def _poll():
  """Drain speedLimitState from the plugin bus; keep the newest and when it arrived."""
  global _sl_sub, _state, _state_t
  import os
  path = '/tmp/plugin_bus/speedLimitState'
  # Recreate the sub if the socket was recycled (speedlimitd restart deletes + rebinds)
  if _sl_sub is not None and not os.path.exists(path):
    try:
      _sl_sub.close()
    except Exception:
      pass
    _sl_sub = None
  if _sl_sub is None and os.path.exists(path):
    try:
      from openpilot.selfdrive.plugins.plugin_bus import PluginSub
      _sl_sub = PluginSub(['speedLimitState'])
    except Exception:
      pass
  if _sl_sub is not None:
    try:
      msg = _sl_sub.drain('speedLimitState')
      if isinstance(msg, tuple) and len(msg) == 2 and isinstance(msg[1], dict):
        _state, _state_t = msg[1], time.monotonic()
    except Exception:
      pass


def _fresh():
  """The newest speedLimitState if it is younger than STATE_MAX_AGE_S, else None."""
  if _state is None or not (0.0 <= time.monotonic() - _state_t <= STATE_MAX_AGE_S):
    return None
  return _state


def _max_kph(state) -> int:
  try:
    return int(state.get('maxKph', 0))
  except (TypeError, ValueError):
    return 0


def _display_text(kph: int, is_metric: bool) -> str:
  return str(kph if is_metric else round(kph * KPH_TO_MPH))


def _label(state) -> str:
  if state.get('mode') == 'manual':
    return 'MANUAL' if state.get('maxLabel') != 'CURVE' else 'CURVE'
  return state.get('maxLabel') or 'MANUAL'


def _max_box(content_rect):
  """(x, y, w, h) of the stock MAX box — identical to hud_renderer._draw_set_speed."""
  w = _MAX_WIDTH_METRIC if ui_state.is_metric else _MAX_WIDTH_IMPERIAL
  x = int(content_rect.x) + _MAX_X_OFFSET + (_MAX_WIDTH_IMPERIAL - w) // 2
  y = int(content_rect.y) + _MAX_Y_OFFSET
  return x, y, w, _MAX_HEIGHT


def _draw_centered(font, text, cx, y, size, color):
  width = measure(font, text, size).x
  rl.draw_text_ex(font, text, rl.Vector2(cx - width / 2, y), size, 0, color)


def _handle_tap(state, box):
  """A tap inside the MAX box asks the daemon for the opposite mode (idempotent set_mode)."""
  x, y, w, h = box
  for ev in gui_app.mouse_events:
    if not ev.left_released:
      continue
    if x <= ev.pos.x <= x + w and y <= ev.pos.y <= y + h:
      mode = 'manual' if state.get('mode') != 'manual' else 'speedlimitd'
      if _tap_pub is not None:
        try:
          _tap_pub.send({'action': 'set_mode', 'mode': mode})
        except Exception:
          pass
      break


def _long_active() -> bool:
  """True exactly when DCC / openpilot controls speed: selfdrive engaged AND the car's
  cruise is enabled (carState.cruiseState.enabled). Not carControl.longActive: that also
  drops under a gas press, where MAX must stay. BMW LKA mode (openpilot steers, the driver
  owns speed) is engaged with DCC off, so it is False here; so is a disengaged car."""
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state as _ui
    return bool(_ui.engaged and _ui.sm['carState'].cruiseState.enabled)
  except Exception:
    return True   # unknown: keep today's behaviour rather than hide MAX


def _dash_override(is_metric):
  """What the stock box shows before engagement: '-', grey/dark-grey (hud_renderer)."""
  out = {'set_speed_text': '\u2013'}
  try:
    from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
    out.update(max_color=COLORS.GREY, set_speed_color=COLORS.DARK_GREY)
  except Exception:
    pass
  return out


def on_state_subscriptions(services):
  """Hook callback for ui.state_subscriptions (no-op, speedLimitState is on the plugin bus)."""
  return services


def on_hud_set_speed_override(default, max_color, set_speed_color, set_speed, is_metric):
  """Hook callback for ui.hud_set_speed_override (called only while cruise is set).

  Fresh state, longitudinal active, maxKph > 0: the stock box shows MAX. Longitudinal not
  active (LKA mode, or disengaged with a leftover set speed): the stock '-'. Otherwise stock."""
  global _cruise_set_frame
  _cruise_set_frame = True
  _poll()
  state = _fresh()
  if state is None:
    return default
  if not _long_active():
    return _dash_override(is_metric)   # LKA / disengaged: no MAX information at all
  if _max_kph(state) <= 0:
    return default
  return {'set_speed_text': _display_text(_max_kph(state), is_metric)}


def on_render_overlay(default, content_rect):
  """Hook callback for ui.render_overlay. Called each frame inside scissor mode."""
  global _cruise_set_frame
  cruise_set, _cruise_set_frame = _cruise_set_frame, False
  _ensure_init()
  if rl is None:
    return None
  _poll()
  state = _fresh()
  # Cruise not set (the stock HUD did not call the override this frame) or longitudinal
  # not active (LKA / disengaged; the hook already turned the box to '-'): MAX means
  # nothing, so draw nothing — the stock '-' box shows untouched, no label, no tap
  # zone, no mode tap. The mode cannot be switched here (RESUME is a plain resume on BMW in LKA /
  # disengaged); the mode chosen earlier persists.
  if state is None or not cruise_set or not _long_active():
    return None

  box = _max_box(content_rect)
  try:
    from openpilot.selfdrive.ui.onroad.overlay_zones import register_rect_zone
    register_rect_zone(*box)   # a tap on the box must not toggle the sidebar
  except ImportError:
    pass

  x, y, w, h = box
  _draw_centered(_font_medium, _label(state), x + w / 2, y + h + LABEL_GAP, LABEL_FONT_SIZE,
                 rl.Color(255, 255, 255, 255))
  _handle_tap(state, box)
  return None


def on_vehicle_settings(items, CP):
  """ui.vehicle_settings: the Driving-panel "Curve Speed (speedlimitd)" toggle.

  ON (default): speedlimitd's curve and lateral-acceleration speed caps run and
  planner_hook switches off openpilot's own CurveSpeed (openpilot 1.0), so there is
  one curve-speed owner. OFF: the caps are off and CurveSpeed is the only one.
  The param is a plain file in the plugin's runtime data dir; both the daemon and
  planner_hook re-read it within a few seconds, no restart. Shown for every car.
  """
  from openpilot.system.ui.widgets.list_view import toggle_item
  from config import read_plugin_param, write_plugin_param

  items.append(toggle_item(
    "Curve Speed (speedlimitd)",
    "ON: speedlimitd's curve and lateral-acceleration speed caps slow the car for bends, and openpilot's own "
    "CurveSpeed is switched off. OFF: only openpilot's CurveSpeed slows for bends. Applies within a few seconds.",
    read_plugin_param('speedlimitd', 'CurveSpeedEnabled') != '0',
    callback=lambda state: write_plugin_param('speedlimitd', 'CurveSpeedEnabled', '1' if state else '0'),
  ))
  return items
