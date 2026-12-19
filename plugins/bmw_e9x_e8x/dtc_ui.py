"""BMW fault-code service icon and fault page (UI half of the fault code scan, see dtc_scan.py).

Reads data/dtc.json (written by the ignition-on scan) and data/dtc_clear_request.json, draws a round
service icon left of the temperature block on the driving screen, and opens a "Vehicle service" page
when the icon is tapped.

Icon: red = at least one code found; yellow = a clear is queued (overrides red). In every other
state (no codes, not scanned, scan interrupted, no module answered, tester attached, ...) there is
no icon at all, no tap zone and no page: load_state's colour is then None, and its `reason` is kept
only for diagnostics (tests). Hidden too when the Fault Code Scan toggle (data/DtcScan) is off.

The page exists only while the icon does (red or yellow) and opens only at standstill
(carState.standstill). A pushed page hides the road view and the alerts, so it closes itself when
vEgo > 0.5 m/s, after 10 s while started, when started turns False, or when the state turns None
(the scan file changed under it); a ConfirmDialog stacked on it closes with it (on_pre_end_drawing,
the same pattern as c3_compat/ssd_overlay.py). Buttons: Ignore (back, nothing remembered) and Clear
(only when red and at standstill; ConfirmDialog, then data/dtc_clear_request.json, applied at the
next ignition-on by dtc_scan.py). There is no cancel for a queued clear.

ALL UI imports (raylib_nb, openpilot.system.ui.*, ui_state, fonts) stay inside functions and the page
classes are defined inside a function: every process that runs plugin hooks may import this module.
The pure functions at the top (load_state, write_clear_request, may_open, clear_enabled, should_close,
build_lines, plan_page) need only the standard library. Nothing here raises into the render path.
"""
import json
import os
import time

_PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))
_DATA_DIR = os.path.join(_PLUGIN_DIR, 'data')

TOGGLE_FILE = 'DtcScan'
RESULT_FILE = 'dtc.json'
REQUEST_FILE = 'dtc_clear_request.json'

STANDSTILL_V = 0.5          # m/s: page closes above this
PAGE_TIMEOUT_S = 10.0       # while started
TAP_COOLDOWN_S = 0.5        # ignore taps this long after the page closed (its own release event)

# colours follow ui_overlay.py's temperature palette (COD dashboard colours)
RGB = {
  'red': (239, 68, 68),
  'yellow': (234, 179, 8),
}

_SKIP_REASONS = {
  'tester_present': "diagnostic tester attached at start",
  'moving': "car was moving at start",
  'no_speed': "no speed signal at start",
}
_VALID_SKIPPED = (None, 'moving', 'no_speed', 'tester_present', 'moved')
_VALID_REPLIES = ('ok', 'no_reply', 'refused', 'not_asked')
_DISPLAY_NAMES = {0x12: 'DME', 0x17: 'EKP', 0x18: 'EGS', 0x29: 'DSC'}


# -- state (pure) --------------------------------------------------------------

def _is_num(v):
  return isinstance(v, (int, float)) and not isinstance(v, bool)


def _clean_codes(raw):
  if not isinstance(raw, list):
    return None
  out = []
  for c in raw:
    if not isinstance(c, dict) or not isinstance(c.get('code'), str) or type(c.get('status')) is not int:
      return None
    out.append({'code': c['code'], 'status': c['status']})
  return out


def _clean_modules(raw):
  if not isinstance(raw, list):
    return None
  out = []
  for m in raw:
    if not isinstance(m, dict) or type(m.get('addr')) is not int or m.get('reply') not in _VALID_REPLIES:
      return None
    codes = _clean_codes(m.get('codes'))
    if codes is None:
      return None
    name = m.get('name') if isinstance(m.get('name'), str) else _DISPLAY_NAMES.get(m['addr'], f"0x{m['addr']:02X}")
    out.append({'addr': m['addr'], 'name': name, 'reply': m['reply'], 'codes': codes})
  return out


def _clean_clear(raw):
  if not isinstance(raw, list):
    return None
  out = []
  for c in raw:
    if not isinstance(c, dict) or type(c.get('addr')) is not int or not isinstance(c.get('result'), str):
      return None
    before = _clean_codes(c.get('before', []))
    if before is None:
      return None
    name = c.get('name') if isinstance(c.get('name'), str) else _DISPLAY_NAMES.get(c['addr'], f"0x{c['addr']:02X}")
    out.append({'addr': c['addr'], 'name': name, 'before': before, 'result': c['result']})
  return out


def _state(colour=None, reason=None, **kw):
  s = {'colour': colour, 'reason': reason, 'age_s': None, 'modules': [], 'clear': [],
       'queued': False, 'skipped': None, 'tx_rejected': 0, 'scan_mono': None}
  s.update(kw)
  return s


def _load_scan(data_dir, boot_id, started_mono, now_mono):
  """The scan result for THIS start: a state dict with colour/reason, never queued."""
  path = os.path.join(data_dir, RESULT_FILE)
  try:
    with open(path) as f:
      d = json.load(f)
  except FileNotFoundError:
    return _state(None, "not run yet")
  except Exception:
    return _state(None, "scan data unreadable")
  if not isinstance(d, dict) or d.get('version') != 1:
    return _state(None, "scan data unreadable")
  scan_mono, skipped = d.get('scan_mono'), d.get('skipped')
  modules, clear = _clean_modules(d.get('modules')), _clean_clear(d.get('clear', []))
  tx_rejected = d.get('tx_rejected', 0)
  if (not isinstance(d.get('boot_id'), str) or not _is_num(scan_mono) or skipped not in _VALID_SKIPPED
      or modules is None or clear is None or type(tx_rejected) is not int):
    return _state(None, "scan data unreadable")
  if d['boot_id'] != boot_id or not (started_mono <= scan_mono <= now_mono):
    return _state(None, "no scan this start")

  info = dict(modules=modules, clear=clear, skipped=skipped, tx_rejected=tx_rejected,
              scan_mono=float(scan_mono), age_s=float(now_mono - scan_mono))
  if any(m['codes'] for m in modules):
    return _state('red', None, **info)  # also in an interrupted scan (drove off, tester appeared mid-scan)
  if skipped in _SKIP_REASONS:
    return _state(None, _SKIP_REASONS[skipped], **info)
  if skipped == 'moved':
    return _state(None, "scan interrupted", **info)
  if not any(m['reply'] == 'ok' for m in modules):  # also when the panda rejected the first frame (rest not_asked)
    reason = "no module answered"
    if tx_rejected > 0:
      reason += f", panda rejected {tx_rejected} frames"
    return _state(None, reason, **info)
  if any(m['reply'] == 'not_asked' for m in modules):
    return _state(None, "scan interrupted", **info)
  return _state(None, "no fault codes", **info)


def load_state(data_dir, boot_id, started_mono, now_mono):
  """Icon / page state: {"colour", "reason", "age_s", "modules", "clear", ...}. Never raises.

  colour is 'red' (at least one code), 'yellow' (clear queued) or None (no icon). `reason` says why
  it is None (diagnostics only; nothing displays it).

  dtc.json counts as this start's scan when its boot_id matches and started_mono <= scan_mono <= now_mono
  (started_mono = deviceState.startedMonoTime / 1e9). A queued clear request makes the icon yellow
  regardless of the scan.
  """
  try:
    s = _load_scan(data_dir, boot_id, started_mono, now_mono)
  except Exception:
    s = _state(None, "scan data unreadable")
  try:
    if os.path.exists(os.path.join(data_dir, REQUEST_FILE)):
      s['queued'] = True
      s['colour'] = 'yellow'
      s['reason'] = "clear queued"
  except OSError:
    pass
  return s


def write_clear_request(data_dir, modules):
  """modules: [{"addr": int, "codes": ["5E20", ...]}] -> data/dtc_clear_request.json (atomic)."""
  os.makedirs(data_dir, exist_ok=True)
  path = os.path.join(data_dir, REQUEST_FILE)
  tmp = path + '.tmp'
  body = {'modules': [{'addr': int(m['addr']), 'codes': [str(c) for c in m['codes']]} for m in modules]}
  try:
    with open(tmp, 'w') as f:
      json.dump(body, f)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  finally:
    try:
      os.unlink(tmp)
    except OSError:
      pass


# -- page logic (pure) -------------------------------------------------------------

def clear_enabled(colour, standstill):
  """Clear is offered only when the icon is red (codes found) and the car is stopped."""
  return colour == 'red' and bool(standstill)


def may_open(standstill):
  return bool(standstill)


def should_close(started, v_ego, opened_mono, now_mono):
  """The page hides the road view and the alerts: close on drive-off, after 10 s, or when started turns False."""
  if not started:
    return True
  return v_ego > STANDSTILL_V or (now_mono - opened_mono) >= PAGE_TIMEOUT_S


def age_text(age_s):
  if age_s is None:
    return ""
  minutes = int(age_s // 60)
  return "Scanned just now" if minutes < 1 else f"Scanned {minutes} min ago"


def format_row(name, addr, code, status):
  return f"{name} (0x{addr:02X})   {code}   status 0x{status:02X}"


def _mod_label(m):
  return f"{m['name']} (0x{m['addr']:02X})"


def clear_result_text(c):
  r, label = c['result'], _mod_label(c)
  if r == 'ok':
    return f"{label}: codes cleared"
  if r == 'no_reply':
    return f"{label}: no answer, clear still queued"
  if r == 'cancelled:new_codes':
    return f"{label}: not cleared, new codes found"
  if r.startswith('refused:'):
    return f"{label}: refused ({r.split(':', 1)[1]}), still queued"
  return f"{label}: {r}"


def _entries(state):
  """Body lines of the page as (kind, text, addr); addr is the module of a code row, else None."""
  out = []
  if state['queued']:
    out.append(('pending', "Clear pending \u2014 cycle the ignition (START without the brake if the engine computer refuses)", None))
  for m in state['modules']:
    for c in m['codes']:
      out.append(('row', format_row(m['name'], m['addr'], c['code'], c['status']), m['addr']))
  if state['colour'] == 'yellow' and not state['modules']:
    out.append(('info', "No scan result for this start", None))
  silent = [m for m in state['modules'] if m['reply'] in ('no_reply', 'not_asked')]
  if silent:
    out.append(('warn', "No reply: " + ", ".join(_mod_label(m) for m in silent), None))
  refused = [m for m in state['modules'] if m['reply'] == 'refused']
  if refused:
    out.append(('warn', "Refused: " + ", ".join(_mod_label(m) for m in refused), None))
  for c in state['clear']:
    out.append(('clear', clear_result_text(c), None))
  return out


def build_lines(state):
  """Body lines of the page as (kind, text); kinds: pending, row, warn, info, clear."""
  return [(k, t) for k, t, _ in _entries(state)]


def _wrap(text, size, max_w, measure):
  words, out, cur = text.split(' '), [], ''
  for w in words:
    trial = w if not cur else cur + ' ' + w
    if cur and measure(trial, size) > max_w:
      out.append(cur)
      cur = w
    else:
      cur = trial
  if cur:
    out.append(cur)
  return out


def plan_page(state, size, max_w, capacity, measure):
  """Wrap the body to max_w and keep at most `capacity` text lines.

  Returns {"lines": [(kind, text)], "clear": [{"addr", "codes"}], "cut": bool}. When lines are cut the last
  one reads "... N more", plus " (not cleared)" if code rows were among them. `clear` holds only the
  modules whose code rows were ALL displayed: Clear must never queue a code the user did not see.
  """
  parts = []
  for kind, text, addr in _entries(state):
    for part in _wrap(text, size, max_w, measure):
      parts.append((kind, part, addr))
  if len(parts) <= capacity:
    shown, cut = parts, []
  else:
    keep = max(capacity - 1, 0)
    shown, cut = parts[:keep], parts[keep:]
  total, seen = {}, {}
  for kind, _, addr in parts:
    if kind == 'row':
      total[addr] = total.get(addr, 0) + 1
  for kind, _, addr in shown:
    if kind == 'row':
      seen[addr] = seen.get(addr, 0) + 1
  complete = {a for a, n in total.items() if seen.get(a, 0) == n}
  lines = [(k, t) for k, t, _ in shown]
  if cut:
    note = f"... {len(cut)} more" + (" (not cleared)" if any(k == 'row' for k, _, _ in cut) else "")
    lines.append(('info', note))
  return {'lines': lines, 'clear': [m for m in codes_to_clear(state) if m['addr'] in complete], 'cut': bool(cut)}


def confirm_text(n):
  return (f"Clear fault codes in {n} module{'s' if n != 1 else ''} at the next ignition-on? "
          "Clearing also resets emission readiness and may reset learned adaptations.")


def codes_to_clear(state):
  """The modules that reported codes, with the codes the user is shown (the clear request body)."""
  return [{'addr': m['addr'], 'codes': [c['code'] for c in m['codes']]} for m in state['modules'] if m['codes']]


# -- runtime (UI) ------------------------------------------------------------------

_page = None
_dialog = None
_opened_at = 0.0
_closed_at = -1e9
_page_cls = None
_boot = None
_cache = {'key': None, 'state': None}


def _boot_id():
  global _boot
  if _boot is None:
    try:
      with open('/proc/sys/kernel/random/boot_id') as f:
        _boot = f.read().strip()
    except OSError:
      _boot = ''
  return _boot


def _mtime(path):
  try:
    return os.stat(path).st_mtime_ns
  except OSError:
    return None


def _toggle_on():
  try:
    with open(os.path.join(_DATA_DIR, TOGGLE_FILE)) as f:
      return f.read().strip() == '1'
  except OSError:
    return False


def _started_mono(ui_state):
  try:
    return float(ui_state.sm['deviceState'].startedMonoTime) / 1e9
  except Exception:
    return float('inf')  # unknown start: nothing counts as this start's scan


def _current_state(ui_state, data_dir=None):
  """load_state with a cache keyed on the files' mtimes (a stat per frame, JSON only on change)."""
  data_dir = data_dir or _DATA_DIR
  started = _started_mono(ui_state)
  key = (_mtime(os.path.join(data_dir, RESULT_FILE)), _mtime(os.path.join(data_dir, REQUEST_FILE)), started, data_dir)
  if _cache['key'] != key or _cache['state'] is None:
    _cache['key'] = key
    _cache['state'] = load_state(data_dir, _boot_id(), started, time.monotonic())
  return _cache['state']


def _standstill(ui_state):
  try:
    return bool(ui_state.sm['carState'].standstill)
  except Exception:
    return False


def _v_ego(ui_state):
  try:
    return float(ui_state.sm['carState'].vEgo)
  except Exception:
    return 0.0


def _mark_closed():
  global _page, _dialog, _closed_at
  _page = None
  _dialog = None
  _closed_at = time.monotonic()


def close_page(gui_app):
  """Pop a ConfirmDialog stacked on the page, then the page, top first."""
  for w in (_dialog, _page):
    try:
      if w is not None and gui_app.widget_in_stack(w):
        gui_app.pop_widget(gui_app._nav_stack.index(w))
    except Exception:
      pass
  _mark_closed()


def _must_close(ui_state, now):
  """The page has to go: drive-off, 10 s, started False, or nothing left to show (scan file changed)."""
  return (should_close(bool(ui_state.started), _v_ego(ui_state), _opened_at, now)
          or _current_state(ui_state)['colour'] is None)


def _auto_close(gui_app, ui_state, now):
  if _page is None:
    return
  if not gui_app.widget_in_stack(_page):
    _mark_closed()  # popped elsewhere
    return
  if _must_close(ui_state, now):
    close_page(gui_app)


def on_pre_end_drawing(default):
  """ui.pre_end_drawing: runs every frame, also while the page is the only widget rendered."""
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.system.ui.lib.application import gui_app
    _auto_close(gui_app, ui_state, time.monotonic())
  except Exception:
    pass
  return default


def _on_clear_confirmed(gui_app, modules):
  """ConfirmDialog confirm: queue the clear for the next ignition-on and leave the page."""
  global _dialog
  _dialog = None
  try:
    write_clear_request(_DATA_DIR, modules)
    _cache['key'] = None
  except Exception:
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.error("bmw_dtc_clear_request_write_failed")
    except Exception:
      pass
  close_page(gui_app)


def _open_confirm(gui_app, modules):
  """`modules`: the clear request body, only modules whose codes were all shown on the page."""
  global _dialog
  if not modules or _dialog is not None:
    return
  from openpilot.system.ui.widgets import DialogResult
  from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
  text = confirm_text(len(modules))

  def on_result(result):
    global _dialog
    if result == DialogResult.CONFIRM:
      _on_clear_confirmed(gui_app, modules)
    else:
      _dialog = None

  dialog = ConfirmDialog(text, "Clear", callback=on_result)
  gui_app.push_widget(dialog)
  _dialog = dialog


def _make_page_class():
  """The page widget; defined inside a function so no UI module is imported at module load."""
  import raylib_nb as rl
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app, FontWeight
  from openpilot.system.ui.widgets import Widget
  from openpilot.system.ui.widgets.button import Button, ButtonStyle
  from fonts import get_font, measure

  class FaultPage(Widget):
    OUTER = 100          # panel margin (the stock ConfirmDialog uses 200 on this 2160x1080 screen)
    INNER = 60
    TITLE_SIZE = 72
    SUB_SIZE = 44
    BODY_SIZE = 50
    LINE_H = 62
    BTN_H = 150
    BTN_GAP = 40
    BG = (27, 27, 27)
    KIND_COLOUR = {'pending': (234, 179, 8), 'row': (239, 68, 68), 'warn': (234, 179, 8), 'ok': (34, 197, 94),
                   'info': (180, 180, 180), 'clear': (200, 200, 200)}

    def __init__(self):
      super().__init__()
      self._ignore_btn = Button("Ignore", self._on_ignore)
      self._clear_btn = Button("Clear", self._on_clear, button_style=ButtonStyle.DANGER)
      self._clearable = []   # the modules whose codes the last render showed completely

    @property
    def covers_screen(self):
      return True

    def hide_event(self):
      super().hide_event()
      if _page is self:
        _mark_closed()

    def _on_ignore(self):
      close_page(gui_app)

    def _on_clear(self):
      st = _current_state(ui_state)
      if clear_enabled(st['colour'], _standstill(ui_state)) and self._clearable:
        _open_confirm(gui_app, list(self._clearable))

    @staticmethod
    def _col(rgb, a=255):
      return rl.Color(rgb[0], rgb[1], rgb[2], a)

    def _text(self, font, text, x, y, size, rgb):
      rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, self._col(rgb))

    def _render(self, rect):
      """Fail closed: the page applies the close rule itself and closes on any exception, so a missing
      or broken ui.pre_end_drawing hook can never leave the road view and the alerts hidden. The hook
      still covers the case where a ConfirmDialog is on top (this page is not rendered then)."""
      try:
        if _must_close(ui_state, time.monotonic()):
          close_page(gui_app)
          return
        self._draw_page()
      except Exception:
        close_page(gui_app)

    def _draw_page(self):
      font = get_font(FontWeight.SEMI_BOLD)
      if font is None:
        return
      st = _current_state(ui_state)
      colour = st['colour']
      standstill = _standstill(ui_state)
      panel = rl.Rectangle(self.OUTER, self.OUTER - 20, gui_app.width - 2 * self.OUTER, gui_app.height - 2 * self.OUTER + 40)
      rl.draw_rectangle_rec(panel, self._col(self.BG))
      x, y = panel.x + self.INNER, panel.y + self.INNER - 10
      w = panel.width - 2 * self.INNER

      # header: title left, status dot + word right
      self._text(font, "Vehicle service", x, y, self.TITLE_SIZE, (228, 228, 228))
      word = {'red': "Fault codes found", 'yellow': "Clear queued"}[colour]
      ws = measure(font, word, self.SUB_SIZE).x
      dot_r = 16
      self._text(font, word, x + w - ws, y + 18, self.SUB_SIZE, RGB[colour])
      rl.draw_circle(int(x + w - ws - 24 - dot_r), int(y + 18 + self.SUB_SIZE / 2), dot_r, self._col(RGB[colour]))
      y += self.TITLE_SIZE + 14
      sub = age_text(st['age_s'] if st['scan_mono'] is None else time.monotonic() - st['scan_mono'])
      if sub:
        self._text(font, sub, x, y, self.SUB_SIZE, (150, 150, 150))
      y += self.SUB_SIZE + 24
      rl.draw_line_ex(rl.Vector2(x, y), rl.Vector2(x + w, y), 2, self._col((70, 70, 70)))
      y += 20

      # body first: it decides which modules Clear may touch (only fully displayed ones)
      btn_y = panel.y + panel.height - self.INNER + 10 - self.BTN_H
      capacity = max(int((btn_y - 20 - y) // self.LINE_H), 1)
      plan = plan_page(st, self.BODY_SIZE, w, capacity, lambda t, s: measure(font, t, s).x)
      self._clearable = plan['clear']
      for kind, text in plan['lines']:
        self._text(font, text, x, y, self.BODY_SIZE, self.KIND_COLOUR.get(kind, (200, 200, 200)))
        y += self.LINE_H

      if clear_enabled(colour, standstill) and self._clearable:
        bw = (w - self.BTN_GAP) / 2
        self._ignore_btn.render(rl.Rectangle(x, btn_y, bw, self.BTN_H))
        self._clear_btn.render(rl.Rectangle(x + bw + self.BTN_GAP, btn_y, bw, self.BTN_H))
      else:
        self._ignore_btn.render(rl.Rectangle(x, btn_y, w, self.BTN_H))

  return FaultPage


def _page_class():
  global _page_cls
  if _page_cls is None:
    _page_cls = _make_page_class()
  return _page_cls


def _open_page(gui_app, standstill):
  global _page, _opened_at
  now = time.monotonic()
  if _page is not None or not may_open(standstill) or now - _closed_at < TAP_COOLDOWN_S:
    return
  page = _page_class()()
  _page = page
  _opened_at = now
  try:
    gui_app.push_widget(page)
  except Exception:
    _page = None


def _tapped(gui_app, x, y, w, h):
  """A left-button release inside the rect (same as ssd_overlay / speedlimitd)."""
  for ev in gui_app.mouse_events:
    if ev.left_released and x <= ev.pos.x <= x + w and y <= ev.pos.y <= y + h:
      return True
  return False


HIDDEN_ICON_SIZE = 144   # fixed diameter when the temperature block is not drawn
ICON_GAP = 20


def icon_rect(content_rect, temps_rect):
  """Round icon as tall as the temperature block's background rect, 20 px left of it and
  bottom-aligned with it. When the block is hidden: 144 px, where the block would be (right margin
  30 + background pad 12, bottom margin 30)."""
  if temps_rect is not None:
    size = temps_rect.height
    right = temps_rect.x - ICON_GAP
    bottom = temps_rect.y + temps_rect.height
  else:
    size = HIDDEN_ICON_SIZE
    right = content_rect.x + content_rect.width - 30 + 12   # ui_overlay: RIGHT_MARGIN 30, background pad 12
    bottom = content_rect.y + content_rect.height - 30      # BOTTOM_MARGIN 30
  return right - size, bottom - size, size, size


def _draw_engine_glyph(rl, cx, cy, col, size):
  """A small engine silhouette from rectangles (block, intake, pulley, gearbox flange), scaled to the icon."""
  k = 1.3 * size / 72   # 1.3 per drawing unit at the original 72 px size

  def r(dx, dy, w, h):
    return rl.Rectangle(cx + dx * k, cy + dy * k, w * k, h * k)
  rl.draw_rectangle_rounded(r(-12, -4, 24, 17), 0.2, 4, col)    # block
  rl.draw_rectangle_rec(r(-3, -12, 6, 8), col)                  # intake neck
  rl.draw_rectangle_rec(r(-9, -15, 18, 3), col)                 # intake cap
  rl.draw_rectangle_rec(r(-17, -1, 5, 10), col)                 # pulley
  rl.draw_rectangle_rec(r(-21, 2, 4, 4), col)                   # pulley nub
  rl.draw_rectangle_rec(r(12, 1, 7, 8), col)                    # gearbox flange


def _draw_icon(rl, x, y, size, colour):
  rgb = RGB[colour]
  cx, cy = x + size / 2, y + size / 2
  ring = max(3, 5 * size / 72)
  rl.draw_circle(int(cx), int(cy), size / 2, rl.Color(0, 0, 0, 150))
  rl.draw_ring(rl.Vector2(cx, cy), size / 2 - ring, size / 2, 0, 360, 48, rl.Color(rgb[0], rgb[1], rgb[2], 255))
  _draw_engine_glyph(rl, cx, cy, rl.Color(rgb[0], rgb[1], rgb[2], 255), size)


def draw(content_rect, temps_rect):
  """Called by ui_overlay.on_render_overlay on every path once the font is loaded. Never raises."""
  try:
    if not _toggle_on():
      return None
    import raylib_nb as rl
    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.system.ui.lib.application import gui_app
    st = _current_state(ui_state)
    if st['colour'] is None:
      return None  # no codes, no scan, interrupted, ...: no icon, no tap zone
    x, y, w, h = icon_rect(content_rect, temps_rect)
    _draw_icon(rl, x, y, w, st['colour'])
    from openpilot.selfdrive.ui.onroad.overlay_zones import register_rect_zone
    register_rect_zone(x, y, w, h)  # a tap on the icon must not toggle the sidebar
    if _tapped(gui_app, x, y, w, h):
      _open_page(gui_app, _standstill(ui_state))
  except Exception:
    pass
  return None
