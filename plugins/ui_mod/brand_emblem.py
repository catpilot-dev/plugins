"""Brand emblem on the onroad view (ui.render_overlay): the white brand icon on a 30 % black circle, with a ring
in the colour of the driving personality.

It sits where openpilot 0.11's experimental-mode button did, in the top-right corner of the content
rect (the button's spot and size, from 0.11.2 hud_renderer: x = right - 30 - 192, y = top + 30, 192 px).
openpilot 1.0 removed that button; the emblem is a plain overlay now: no taps, no params, no mode state.

The brand comes from ui_state.CP, which 1.0's UI params thread fills in after the first frames: until
the car is known the lookup is retried every VEHICLE_RETRY_S (not every frame). The icon is loaded and
resized once. Which icon: brand_logo.logo_name. A car with no icon in logos/icons draws nothing.

The ring follows selfdriveState.personality every frame, in openpilot's own border and alert colours. It shows
only while openpilot controls the speed: none in BMW LKA mode, disengaged, or without longitudinal control, and
none before the first selfdriveState of the drive (the capnp default would show as Aggressive).

ALL imports MUST be lazy (inside functions, not module level) — hooks load during __init__
mid-import, and module-level UI imports will crash.
"""
import os
import time

BORDER = 30            # stock UI_CONFIG.border_size (0.11.2)
BUTTON_SIZE = 192      # stock UI_CONFIG.button_size (0.11.2)
ICON_MAX = BUTTON_SIZE - 24   # the icon fits the circle with a 12 px gap to its edge
BG_RGBA = (0, 0, 0, 77)       # 30 % black
RING_WIDTH = 12        # the gap between the icon and the circle's edge
VEHICLE_RETRY_S = 1.0  # ui_state.CP arrives after the first frames: ask again until it has

_texture = None        # the resized white icon, once loaded
_resolved = False      # the car is known (and its icon loaded, or there is none): stop looking
_tried_t = None        # monotonic time of the last CP lookup


def button_rect(content_rect):
  """(x, y, w, h) of the old experimental button: top-right of the content rect, BORDER in from both edges."""
  return (content_rect.x + content_rect.width - BORDER - BUTTON_SIZE, content_rect.y + BORDER, BUTTON_SIZE, BUTTON_SIZE)


def _load_icon(rl, CP):
  from brand_logo import logo_name
  from config import PLUGINS_REPO_DIR
  icons_dir = os.path.join(PLUGINS_REPO_DIR, 'logos', 'icons')
  name = logo_name(CP, icons_dir)
  if name is None:
    return None
  image = rl.load_image(os.path.join(icons_dir, f'{name}.png'))
  scale = ICON_MAX / max(image.width, image.height)
  rl.image_resize(image, int(image.width * scale), int(image.height * scale))
  texture = rl.load_texture_from_image(image)
  rl.unload_image(image)
  return texture if texture.id != 0 else None


def _resolve(rl):
  """Look up the car and load its icon, at most once per VEHICLE_RETRY_S until the brand is known."""
  global _texture, _resolved, _tried_t
  now = time.monotonic()
  if _tried_t is not None and now - _tried_t < VEHICLE_RETRY_S:
    return
  _tried_t = now
  from openpilot.selfdrive.ui.ui_state import ui_state
  CP = ui_state.CP
  brand = getattr(CP, 'brand', '') if CP is not None else ''
  if not brand:
    return   # CarParams not there yet: ask again later
  _resolved = True
  try:
    _texture = _load_icon(rl, CP)
  except Exception:
    _texture = None


def _ring_color():
  """The personality's colour, or None for no ring."""
  from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
  if not ui_state.has_longitudinal_control or not ui_state.received_since_started('selfdriveState'):
    return None
  if not (ui_state.engaged and ui_state.sm['carState'].cruiseState.enabled):   # LKA mode or disengaged
    return None
  from openpilot.selfdrive.ui.onroad.alert_renderer import ALERT_COLORS, AlertStatus
  from openpilot.selfdrive.ui.onroad.augmented_road_view import BORDER_COLORS
  return {
    'aggressive': ALERT_COLORS[AlertStatus.userPrompt],
    'standard': BORDER_COLORS[UIStatus.ENGAGED],
    'relaxed': BORDER_COLORS[UIStatus.DISENGAGED],
  }.get(str(ui_state.sm['selfdriveState'].personality))


def _draw_ring(rl, cx, cy, radius):
  """Never raises: the emblem is drawn with or without a ring."""
  try:
    color = _ring_color()
    if color is not None:
      rl.draw_ring(rl.Vector2(cx, cy), radius - RING_WIDTH, radius, 0, 360, 36, color)
  except Exception:
    pass


def on_render_overlay(default, content_rect):
  try:
    import raylib_nb as rl
    if not _resolved:
      _resolve(rl)
    if _texture is None:
      return default
    x, y, w, h = button_rect(content_rect)
    cx = int(x + w // 2)
    cy = int(y + h // 2)
    rl.draw_circle(cx, cy, w / 2, rl.Color(*BG_RGBA))
    _draw_ring(rl, cx, cy, w / 2)
    rl.draw_texture_ex(_texture, rl.Vector2(cx - _texture.width // 2, cy - _texture.height // 2), 0.0, 1.0,
                       rl.Color(255, 255, 255, 255))
  except Exception:
    pass
  return default
