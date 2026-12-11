"""SSD / recording indicator: onroad icon (ui.render_overlay), offroad banner (ui.pre_end_drawing).

  red   "SSD lost - reboot to recover"   the NVMe SSD is gone (see ssd_health). Onroad: an icon;
                                          offroad: a thin banner across the top margin.
  grey  "Not recording"                  SSD not down, but a recording process (RECORDING_PROCS)
                                          should run and is not. Onroad only.

Silent and static: no sound, no flashing.

Tap (red state only, never grey): the onroad pill and the offroad banner open the stock
ConfirmDialog "SSD lost. Reboot the C3 now?"; on Reboot it sets the stock `DoReboot` param, which
manager handles. It works at any time, including while engaged (the user's decision; stock Settings
> Device refuses while engaged). The reboot never happens without the confirm. The onroad pill is
registered as an overlay zone every frame, so the tap does not toggle the sidebar.
Guards: while engaged the prompt says openpilot will disengage; while the UI is started the dialog
(which hides the road view and alerts, only the top widget is rendered) closes itself after 10 s
like Cancel; the confirmed reboot is logged to swaglog (on /data, it survives the SSD loss) as
`c3_ssd_reboot` just before DoReboot is set.

ALL UI imports (pyray, openpilot.system.ui.*, ui_state, fonts) stay inside functions: every
process that runs plugin hooks imports this module. Both callbacks return `default` and never raise.

Placement (screen 2160x1080, content rect = screen inset by the 30 px UI border). The icon is a
dark pill whose right edge sits 24 px left of the experimental-mode button (192 px square at the
content's top-right, inset 30) and whose vertical centre is the button's. The pill grows leftwards
and is kept right of centre + 200 px (the current-speed text). Everything else on the road view is
elsewhere: MAX/set-speed block and speed-limit sign (top-left column), driver-monitoring icon,
screen_capture icon, road-info text, BMW temperature block and LKA badge, alerts (all bottom).
The offroad banner is the top 48 px, right of the 300 px sidebar: the home header starts at y=40
and its text sits in the middle of its 80 px box.
"""
import ssd_health
from recording_filter import RECORDING_PROCS

RED = (201, 34, 49)
GREY = (150, 150, 150)
LABEL_RED = "SSD lost - reboot to recover"
LABEL_GREY = "Not recording"

# Onroad icon layout
BORDER = 30            # UI_BORDER_SIZE / hud border_size
EXP_BUTTON = 192       # experimental-mode button, hud_renderer UIConfig.button_size
GAP = 24               # between the pill and the experimental-mode button
PILL_H = 96
PAD = 20
GLYPH_W, GLYPH_H = 64, 44
FONT_SIZE = 36
MIN_FONT_SIZE = 24
CENTER_CLEAR = 200     # keep this far right of the content's centre line (current-speed text)

# Offroad banner
SIDEBAR_W = 300
BANNER_H = 48
BANNER_FONT = 30

REBOOT_PROMPT = "SSD lost. Reboot the C3 now?"
REBOOT_PROMPT_ENGAGED = "openpilot will disengage immediately - hold the wheel. Reboot the C3 now?"
REBOOT_LABEL = "Reboot"
DIALOG_TIMEOUT_S = 10.0   # while started: the dialog hides the road view, so it cancels itself
TAP_COOLDOWN_S = 0.5   # ignore taps this long after the dialog closes (its own release event)

_monitor = None
_dialog_open = False
_dialog = None
_opened_at = 0.0
_closed_at = -1e9


def recording_down(procs) -> bool:
  """Some recording process should be running and is not."""
  return any(p.name in RECORDING_PROCS and p.shouldBeRunning and not p.running for p in procs)


def indicator(ssd_state: str, rec_down: bool, started: bool):
  if ssd_state == ssd_health.SSD_DOWN:
    return "red"
  if rec_down and started:
    return "grey"
  return None


def _get_monitor():
  global _monitor
  if _monitor is None:
    _monitor = ssd_health.SsdMonitor()
  return _monitor


def _current(ui_state):
  """(indicator, started) from the SSD state and managerState."""
  started = bool(ui_state.started)
  ssd = _get_monitor().state()[0]
  rec = False
  try:
    sm = ui_state.sm
    if sm.alive["managerState"]:
      rec = recording_down(sm["managerState"].processes)
  except Exception:
    rec = False
  return indicator(ssd, rec, started), started


def icon_rect(content_rect, text_w):
  """Pill rect: right edge GAP left of the experimental-mode button, centred on it vertically."""
  w = PAD + GLYPH_W + PAD // 2 + text_w + PAD
  right = content_rect.x + content_rect.width - BORDER - EXP_BUTTON - GAP
  cy = content_rect.y + BORDER + EXP_BUTTON / 2
  return right - w, cy - PILL_H / 2, w, PILL_H


def _tapped(gui_app, x, y, w, h) -> bool:
  """A left-button release inside the rect, same as speedlimitd's _handle_tap."""
  for ev in gui_app.mouse_events:
    if ev.left_released and x <= ev.pos.x <= x + w and y <= ev.pos.y <= y + h:
      return True
  return False


def _mark_closed():
  global _dialog_open, _dialog, _closed_at
  import time
  _dialog_open = False
  _dialog = None
  _closed_at = time.monotonic()


def _on_reboot_dialog_result(result):
  _mark_closed()
  try:
    from openpilot.system.ui.widgets import DialogResult
    if result != DialogResult.CONFIRM:
      return
    try:
      from openpilot.common.swaglog import cloudlog
      from openpilot.selfdrive.ui.ui_state import ui_state
      cloudlog.event("c3_ssd_reboot", engaged=bool(getattr(ui_state, "engaged", False)),
                     started=bool(getattr(ui_state, "started", False)))
    except Exception:
      pass   # a logging failure must not stop a confirmed reboot
    from openpilot.common.params import Params
    Params().put_bool("DoReboot", True)
  except Exception:
    pass


def _open_reboot_dialog(gui_app):
  """Push the confirm dialog unless one is already up (or just closed)."""
  global _dialog_open, _dialog, _opened_at
  import time
  if _dialog_open or time.monotonic() - _closed_at < TAP_COOLDOWN_S:
    return
  from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
  from openpilot.selfdrive.ui.ui_state import ui_state
  text = REBOOT_PROMPT_ENGAGED if getattr(ui_state, "engaged", False) else REBOOT_PROMPT
  _dialog_open = True
  try:
    dialog = ConfirmDialog(text, REBOOT_LABEL, callback=_on_reboot_dialog_result)
    gui_app.push_widget(dialog)
    _dialog = dialog
    _opened_at = time.monotonic()
  except Exception:
    _dialog_open = False
    _dialog = None


def _check_dialog_timeout(gui_app, ui_state):
  """While started, an open dialog that has sat for DIALOG_TIMEOUT_S is dismissed like Cancel.

  Runs from ui.pre_end_drawing, which fires every frame even while the dialog is the only
  widget rendered (the onroad render_overlay does not run then).
  """
  import time
  if not _dialog_open or not ui_state.started or time.monotonic() - _opened_at < DIALOG_TIMEOUT_S:
    return
  dialog = _dialog
  try:
    if dialog is not None and gui_app.widget_in_stack(dialog):
      gui_app.pop_widget(gui_app._nav_stack.index(dialog))
  finally:
    _mark_closed()


def _draw_glyph(rl, x, y, color):
  """A small SSD card: body, dark label area, connector teeth."""
  body = rl.Rectangle(x, y, GLYPH_W, GLYPH_H)
  rl.draw_rectangle_rounded(body, 0.2, 6, color)
  rl.draw_rectangle_rec(rl.Rectangle(x + 8, y + 8, GLYPH_W - 24, GLYPH_H - 16), rl.Color(0, 0, 0, 170))
  for i in range(3):
    rl.draw_rectangle_rec(rl.Rectangle(x + GLYPH_W - 12, y + 8 + i * 11, 6, 7), rl.Color(0, 0, 0, 170))


def _draw_icon(rl, content_rect, kind, gui_app):
  from openpilot.system.ui.lib.application import FontWeight
  from fonts import get_font, measure
  font = get_font(FontWeight.SEMI_BOLD)
  if font is None:
    return   # fonts not ready yet, retry next frame
  color, label = (RED, LABEL_RED) if kind == "red" else (GREY, LABEL_GREY)
  chrome = PAD + GLYPH_W + PAD // 2 + PAD
  right = content_rect.x + content_rect.width - BORDER - EXP_BUTTON - GAP
  max_text_w = right - (content_rect.x + content_rect.width / 2 + CENTER_CLEAR) - chrome
  size = FONT_SIZE
  while size > MIN_FONT_SIZE and measure(font, label, size).x > max_text_w:
    size -= 2
  text_size = measure(font, label, size)
  x, y, w, h = icon_rect(content_rect, text_size.x)
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.3, 10, rl.Color(0, 0, 0, 150))
  _draw_glyph(rl, x + PAD, y + (h - GLYPH_H) / 2, rl.Color(color[0], color[1], color[2], 255))
  rl.draw_text_ex(font, label, rl.Vector2(x + PAD + GLYPH_W + PAD // 2, y + (h - text_size.y) / 2),
                  size, 0, rl.Color(255, 255, 255, 255))
  if kind == "red":
    from openpilot.selfdrive.ui.onroad.overlay_zones import register_rect_zone
    register_rect_zone(x, y, w, h)
    if _tapped(gui_app, x, y, w, h):
      _open_reboot_dialog(gui_app)


def _draw_banner(rl, gui_app):
  from openpilot.system.ui.lib.application import FontWeight
  from fonts import get_font, measure
  font = get_font(FontWeight.SEMI_BOLD)
  if font is None:
    return
  rect = rl.Rectangle(SIDEBAR_W, 0, gui_app.width - SIDEBAR_W, BANNER_H)
  rl.draw_rectangle_rec(rect, rl.Color(RED[0], RED[1], RED[2], 235))
  size = measure(font, LABEL_RED, BANNER_FONT)
  rl.draw_text_ex(font, LABEL_RED,
                  rl.Vector2(rect.x + (rect.width - size.x) / 2, (BANNER_H - size.y) / 2),
                  BANNER_FONT, 0, rl.Color(255, 255, 255, 255))
  if _tapped(gui_app, rect.x, rect.y, rect.width, rect.height):
    _open_reboot_dialog(gui_app)


def on_render_overlay(default, content_rect):
  """Onroad icon. Offroad is the banner's job (on_pre_end_drawing)."""
  try:
    import pyray as rl
    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.system.ui.lib.application import gui_app
    kind, started = _current(ui_state)
    if kind is not None and started:
      _draw_icon(rl, content_rect, kind, gui_app)
  except Exception:
    pass
  return default


def on_pre_end_drawing(default):
  """Offroad banner, only for the red state."""
  try:
    import pyray as rl
    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.system.ui.lib.application import gui_app
    _check_dialog_timeout(gui_app, ui_state)
    kind, started = _current(ui_state)
    if kind == "red" and not started:
      _draw_banner(rl, gui_app)
  except Exception:
    pass
  return default
