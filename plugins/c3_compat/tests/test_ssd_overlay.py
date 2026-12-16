"""ssd_overlay: onroad SSD / recording icon and offroad banner (raylib_nb and UI state mocked)."""
import ast
import importlib
import json
import os
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PLUGIN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

SCREEN_W, SCREEN_H = 2160, 1080
RED = (201, 34, 49)
GREY = (150, 150, 150)


class Rect:
  def __init__(self, x, y, w, h):
    self.x, self.y, self.width, self.height = x, y, w, h


class FakeRl:
  """Just enough of raylib_nb: real-valued Rectangle/Vector2/Color, mock draw calls."""
  Rectangle = Rect

  def __init__(self):
    self._m = {}

  @staticmethod
  def Vector2(x, y):
    return SimpleNamespace(x=x, y=y)

  @staticmethod
  def Color(r, g, b, a=255):
    return SimpleNamespace(r=r, g=g, b=b, a=a)

  def __getattr__(self, name):
    if name.startswith('_'):
      raise AttributeError(name)
    return self._m.setdefault(name, MagicMock(name=name))

  def drawn(self):
    return [n for n, m in self._m.items() if n.startswith('draw_') and m.called]


class FakeSm:
  def __init__(self, procs, alive=True):
    self._procs = procs
    self.alive = {"managerState": alive}

  def __getitem__(self, key):
    assert key == "managerState"
    return SimpleNamespace(processes=self._procs)


def proc(name, running=True, should=True):
  return SimpleNamespace(name=name, running=running, shouldBeRunning=should)


class FakeMonitor:
  def __init__(self, state="ok", reason=""):
    self.s = (state, reason)

  def state(self):
    return self.s


@pytest.fixture
def env(monkeypatch):
  rl = FakeRl()
  ui_state = SimpleNamespace(started=True, sm=FakeSm([proc("loggerd"), proc("modeld")]))
  app = SimpleNamespace(width=SCREEN_W, height=SCREEN_H, mouse_events=[], _nav_stack=["main"])
  app.push_widget = MagicMock(name="push_widget", side_effect=lambda w: app._nav_stack.append(w))
  app.pop_widget = MagicMock(name="pop_widget", side_effect=lambda idx=None: app._nav_stack.pop(-1 if idx is None else idx))
  app.widget_in_stack = lambda w: w in app._nav_stack
  cloudlog = MagicMock(name="cloudlog")
  zones = SimpleNamespace(register_rect_zone=MagicMock(name="register_rect_zone"))
  params_inst = MagicMock(name="params")
  dialog_cls = MagicMock(name="ConfirmDialog")
  dialog_result = SimpleNamespace(CONFIRM="CONFIRM", CANCEL="CANCEL")
  fonts = SimpleNamespace(
    get_font=MagicMock(return_value=object()),
    # 0.55 em per char: the red label at 36 px is ~535 px wide
    measure=lambda font, text, size: SimpleNamespace(x=len(text) * size * 0.55, y=size),
  )
  mods = {
    'raylib_nb': rl,
    'fonts': fonts,
    'openpilot': MagicMock(),
    'openpilot.common': MagicMock(),
    'openpilot.common.swaglog': SimpleNamespace(cloudlog=cloudlog),
    'openpilot.system': MagicMock(),
    'openpilot.system.ui': MagicMock(),
    'openpilot.system.ui.lib': MagicMock(),
    'openpilot.system.ui.lib.application': SimpleNamespace(gui_app=app, FontWeight=SimpleNamespace(SEMI_BOLD='SB')),
    'openpilot.selfdrive': MagicMock(),
    'openpilot.selfdrive.ui': MagicMock(),
    'openpilot.selfdrive.ui.ui_state': SimpleNamespace(ui_state=ui_state),
    'openpilot.selfdrive.ui.onroad': MagicMock(),
    'openpilot.selfdrive.ui.onroad.overlay_zones': zones,
    'openpilot.system.ui.widgets': SimpleNamespace(DialogResult=dialog_result),
    'openpilot.system.ui.widgets.confirm_dialog': SimpleNamespace(ConfirmDialog=dialog_cls),
    'openpilot.common.params': SimpleNamespace(Params=MagicMock(return_value=params_inst)),
  }
  for k, v in mods.items():
    monkeypatch.setitem(sys.modules, k, v)
  import ssd_overlay
  importlib.reload(ssd_overlay)
  ssd_overlay._monitor = FakeMonitor()
  return SimpleNamespace(rl=rl, ui=ui_state, mod=ssd_overlay, fonts=fonts, app=app, zones=zones,
                         params=params_inst, dialog=dialog_cls, result=dialog_result, cloudlog=cloudlog)


def content_rect():
  # AugmentedRoadView: screen inset by UI_BORDER_SIZE (30)
  return Rect(30, 30, SCREEN_W - 60, SCREEN_H - 60)


def overlaps(a, b):
  return not (a.x + a.width <= b.x or b.x + b.width <= a.x or a.y + a.height <= b.y or b.y + b.height <= a.y)


# --- pure logic -----------------------------------------------------------

def test_indicator_red_onroad(env):
  assert env.mod.indicator("down", False, True) == "red"
  assert env.mod.indicator("down", True, True) == "red"


def test_indicator_red_offroad(env):
  assert env.mod.indicator("down", False, False) == "red"


def test_indicator_grey_onroad(env):
  assert env.mod.indicator("ok", True, True) == "grey"
  assert env.mod.indicator("absent", True, True) == "grey"


def test_indicator_none_offroad_grey(env):
  assert env.mod.indicator("ok", True, False) is None


def test_indicator_absent_is_none(env):
  assert env.mod.indicator("absent", False, True) is None
  assert env.mod.indicator("absent", False, False) is None
  assert env.mod.indicator("ok", False, True) is None


def test_recording_down_any_proc(env):
  r = env.mod.recording_down
  assert not r([proc("loggerd"), proc("uploader"), proc("modeld", running=False)])  # driving proc: not our business
  for name in ("loggerd", "encoderd", "deleter", "uploader"):
    assert r([proc("modeld"), proc(name, running=False)])
  assert not r([proc("loggerd", running=False, should=False)])   # not supposed to run
  assert not r([])


# --- draw path ------------------------------------------------------------

def texts(env):
  return [c.args[1] for c in env.rl.draw_text_ex.call_args_list]


def test_draw_red(env):
  env.mod._monitor = FakeMonitor("down", "ext4 errors")
  assert env.mod.on_render_overlay("dflt", content_rect()) == "dflt"
  assert texts(env) == ["SSD lost - reboot to recover"]
  assert env.rl.draw_text_ex.call_args.args[5].r == 255   # white text on the dark pill
  # the glyph is drawn in the red state colour
  colours = [(c.args[-1].r, c.args[-1].g, c.args[-1].b) for m in env.rl._m.values() if m.called for c in m.call_args_list
             if c.args and hasattr(c.args[-1], 'r')]
  assert RED in colours


def test_draw_grey(env):
  env.ui.sm = FakeSm([proc("loggerd", running=False), proc("modeld")])
  env.mod.on_render_overlay("dflt", content_rect())
  assert texts(env) == ["Not recording"]
  colours = [(c.args[-1].r, c.args[-1].g, c.args[-1].b) for m in env.rl._m.values() if m.called for c in m.call_args_list
             if c.args and hasattr(c.args[-1], 'r')]
  assert GREY in colours and RED not in colours


def test_draw_nothing(env):
  assert env.mod.on_render_overlay("dflt", content_rect()) == "dflt"
  assert env.rl.drawn() == []


def test_draw_nothing_when_ssd_absent_and_logging(env):
  env.mod._monitor = FakeMonitor("absent")
  env.mod.on_render_overlay("dflt", content_rect())
  env.mod.on_pre_end_drawing("dflt")
  assert env.rl.drawn() == []


def test_no_grey_with_stale_manager_state(env):
  env.ui.sm = FakeSm([proc("loggerd", running=False)], alive=False)
  env.mod.on_render_overlay("dflt", content_rect())
  assert env.rl.drawn() == []


def test_red_beats_grey_onroad(env):
  env.mod._monitor = FakeMonitor("down", "mounted ro")
  env.ui.sm = FakeSm([proc("loggerd", running=False)])
  env.mod.on_render_overlay("dflt", content_rect())
  assert texts(env) == ["SSD lost - reboot to recover"]


def test_banner_offroad_only_when_red(env):
  env.ui.started = False
  env.mod._monitor = FakeMonitor("down", "mounted ro")
  assert env.mod.on_pre_end_drawing("dflt") == "dflt"
  assert texts(env) == ["SSD lost - reboot to recover"]
  # offroad: the onroad icon path draws nothing (banner only)
  env.rl.draw_text_ex.reset_mock()
  env.mod.on_render_overlay("dflt", content_rect())
  assert texts(env) == []


def test_no_banner_onroad(env):
  env.mod._monitor = FakeMonitor("down", "mounted ro")
  env.mod.on_pre_end_drawing("dflt")
  assert env.rl.drawn() == []


def test_no_banner_offroad_when_only_recording_down(env):
  env.ui.started = False
  env.ui.sm = FakeSm([proc("loggerd", running=False)])
  env.mod.on_pre_end_drawing("dflt")
  assert env.rl.drawn() == []


def test_banner_bounded(env):
  env.ui.started = False
  env.mod._monitor = FakeMonitor("down", "mounted ro")
  env.mod.on_pre_end_drawing("dflt")
  assert env.rl.draw_rectangle_rec.call_count + env.rl.draw_rectangle.call_count == 1   # once per frame
  rect = env.rl.draw_rectangle_rec.call_args.args[0]
  assert 0 < rect.height <= 120
  assert rect.x >= 300 and rect.x + rect.width <= SCREEN_W      # clear of the sidebar
  assert rect.y == 0                                              # top margin: over no header content


def test_overlay_never_raises(env):
  env.rl.draw_rectangle_rounded.side_effect = RuntimeError("gl")
  env.rl.draw_text_ex.side_effect = RuntimeError("gl")
  env.mod._monitor = FakeMonitor("down", "x")
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  env.ui.started = False
  env.rl.draw_rectangle_rec.side_effect = RuntimeError("gl")
  assert env.mod.on_pre_end_drawing("d") == "d"
  env.mod._monitor = None
  env.ui.sm = None
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  assert env.mod.on_pre_end_drawing("d") == "d"


def test_monitor_failure_is_quiet(env):
  class Boom:
    def state(self):
      raise RuntimeError("boom")
  env.mod._monitor = Boom()
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  assert env.rl.drawn() == []


def test_font_not_ready_draws_nothing(env):
  env.fonts.get_font.return_value = None
  env.mod._monitor = FakeMonitor("down", "x")
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  assert env.rl.drawn() == []


# --- placement ------------------------------------------------------------

def _pill(env):
  """The background rect of the first rounded rectangle drawn (the pill)."""
  return env.rl.draw_rectangle_rounded.call_args_list[0].args[0]


@pytest.mark.parametrize("scenario", ["red", "grey"])
def test_icon_rect_avoids_other_hud(env, scenario):
  cr = content_rect()
  if scenario == "red":
    env.mod._monitor = FakeMonitor("down", "x")
  else:
    env.ui.sm = FakeSm([proc("loggerd", running=False)])
  env.mod.on_render_overlay("d", cr)
  r = _pill(env)
  # MAX/set-speed block + speed-limit sign column (top-left), generous bounds
  left_col = Rect(cr.x, cr.y, 60 + 200 + 40, 700)
  # current-speed text (centred) incl. a 3-digit value at 176 px, and its unit
  speed = Rect(cr.x + cr.width / 2 - 200, cr.y, 400, 320)
  # bottom band: driver monitoring icon, screen_capture, road info, BMW temps, alerts
  bottom = Rect(cr.x, cr.y + cr.height - 300, cr.width, 300)
  for other in (left_col, speed, bottom):
    assert not overlaps(r, other)
  assert r.x >= cr.x and r.x + r.width <= cr.x + cr.width and r.y >= cr.y
  # openpilot 1.0 removed the experimental-mode button: the pill takes its corner, inset 30
  assert r.x + r.width == cr.x + cr.width - 30
  assert r.y + r.height / 2 == cr.y + 30 + 192 / 2


def test_long_label_shrinks_to_fit(env):
  cr = content_rect()
  env.fonts.measure = lambda font, text, size: SimpleNamespace(x=len(text) * size * 0.9, y=size)
  env.mod._monitor = FakeMonitor("down", "x")
  env.mod.on_render_overlay("d", cr)
  assert env.rl.draw_text_ex.call_args.args[3] < env.mod.FONT_SIZE
  assert _pill(env).x >= cr.x + cr.width / 2 + 200 - 1


# --- tap to reboot (red only) ----------------------------------------------

def tap(env, x, y, released=True):
  env.app.mouse_events[:] = [SimpleNamespace(left_released=released, pos=SimpleNamespace(x=x, y=y))]


def pill_center(env):
  r = _pill(env)
  return r.x + r.width / 2, r.y + r.height / 2


def red_pill_center(env):
  """Render once red (no tap) and return the pill centre."""
  env.mod._monitor = FakeMonitor("down", "x")
  env.app.mouse_events[:] = []
  env.mod.on_render_overlay("d", content_rect())
  c = pill_center(env)
  env.rl.draw_rectangle_rounded.reset_mock()
  return c


def test_red_onroad_registers_zone(env):
  env.mod._monitor = FakeMonitor("down", "x")
  env.mod.on_render_overlay("d", content_rect())
  r = _pill(env)
  env.zones.register_rect_zone.assert_called_once_with(r.x, r.y, r.width, r.height)


def test_grey_onroad_registers_no_zone(env):
  env.ui.sm = FakeSm([proc("loggerd", running=False)])
  env.mod.on_render_overlay("d", content_rect())
  env.zones.register_rect_zone.assert_not_called()


def test_tap_red_opens_confirm(env):
  x, y = red_pill_center(env)
  tap(env, x, y)
  env.mod.on_render_overlay("d", content_rect())
  env.dialog.assert_called_once()
  assert env.dialog.call_args.args[:2] == ("SSD lost. Reboot the C3 now?", "Reboot")
  env.app.push_widget.assert_called_once_with(env.dialog.return_value)
  env.params.put_bool.assert_not_called()   # not before the confirm


def test_tap_red_banner_opens_confirm(env):
  env.ui.started = False
  env.mod._monitor = FakeMonitor("down", "x")
  tap(env, 1000, 20)
  env.mod.on_pre_end_drawing("d")
  env.dialog.assert_called_once()
  tap(env, 100, 20)   # over the sidebar: not the banner
  env.mod._dialog_open = False
  env.dialog.reset_mock()
  env.mod.on_pre_end_drawing("d")
  env.dialog.assert_not_called()


def test_tap_grey_does_nothing(env):
  env.ui.sm = FakeSm([proc("loggerd", running=False)])
  env.mod.on_render_overlay("d", content_rect())
  x, y = pill_center(env)
  tap(env, x, y)
  env.mod.on_render_overlay("d", content_rect())
  env.dialog.assert_not_called()
  env.app.push_widget.assert_not_called()


def test_tap_outside_does_nothing(env):
  x, y = red_pill_center(env)
  for px, py in [(x - 2000, y), (x, y + 400), (500, 500)]:
    tap(env, px, py)
    env.mod.on_render_overlay("d", content_rect())
  tap(env, x, y, released=False)   # press, not release
  env.mod.on_render_overlay("d", content_rect())
  env.dialog.assert_not_called()


def _open(env):
  x, y = red_pill_center(env)
  tap(env, x, y)
  env.mod.on_render_overlay("d", content_rect())
  return env.dialog.call_args.kwargs["callback"]


def test_confirm_sets_do_reboot(env):
  cb = _open(env)
  cb(env.result.CONFIRM)
  env.params.put_bool.assert_called_once_with("DoReboot", True)


def test_confirm_reboots_even_when_engaged(env):
  env.ui.engaged = True
  cb = _open(env)
  cb(env.result.CONFIRM)
  env.params.put_bool.assert_called_once_with("DoReboot", True)


def test_cancel_does_not_reboot(env):
  cb = _open(env)
  cb(env.result.CANCEL)
  env.params.put_bool.assert_not_called()


def test_no_second_dialog_while_open(env):
  cb = _open(env)
  x, y = pill_center(env)
  for _ in range(3):
    tap(env, x, y)
    env.mod.on_render_overlay("d", content_rect())
  assert env.dialog.call_count == 1
  cb(env.result.CANCEL)
  env.mod._closed_at = -1e9   # past the short post-close cooldown
  tap(env, x, y)
  env.mod.on_render_overlay("d", content_rect())
  assert env.dialog.call_count == 2


def test_tap_right_after_close_is_ignored(env):
  cb = _open(env)
  cb(env.result.CANCEL)
  x, y = pill_center(env)
  tap(env, x, y)
  env.mod.on_render_overlay("d", content_rect())
  assert env.dialog.call_count == 1


def test_push_failure_clears_flag(env):
  x, y = red_pill_center(env)
  env.app.push_widget.side_effect = RuntimeError("ui")
  tap(env, x, y)
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  assert env.mod._dialog_open is False


def test_callback_never_raises(env):
  cb = _open(env)
  env.params.put_bool.side_effect = RuntimeError("params")
  cb(env.result.CONFIRM)   # must not raise
  assert env.mod._dialog_open is False


def test_tap_handler_never_raises(env):
  x, y = red_pill_center(env)
  env.app.mouse_events = None
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  env.app.mouse_events = [SimpleNamespace()]   # malformed event
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  env.dialog.side_effect = RuntimeError("dialog")
  env.app.mouse_events = [SimpleNamespace(left_released=True, pos=SimpleNamespace(x=x, y=y))]
  assert env.mod.on_render_overlay("d", content_rect()) == "d"
  env.zones.register_rect_zone.side_effect = RuntimeError("zones")
  assert env.mod.on_render_overlay("d", content_rect()) == "d"


# --- reboot dialog guards ----------------------------------------------------

@pytest.fixture
def clock(monkeypatch):
  import time
  t = [1000.0]
  monkeypatch.setattr(time, "monotonic", lambda: t[0])
  return t


def test_engaged_prompt_text(env):
  env.ui.engaged = True
  _open(env)
  assert env.dialog.call_args.args[:2] == (
    "openpilot will disengage immediately - hold the wheel. Reboot the C3 now?", "Reboot")


def test_not_engaged_prompt_text(env):
  env.ui.engaged = False
  _open(env)
  assert env.dialog.call_args.args[0] == "SSD lost. Reboot the C3 now?"


def test_dialog_auto_cancels_after_timeout_when_started(env, clock):
  _open(env)
  dlg = env.dialog.return_value
  assert dlg in env.app._nav_stack
  clock[0] += 9.9
  env.mod.on_pre_end_drawing("d")
  assert dlg in env.app._nav_stack and env.mod._dialog_open
  clock[0] += 0.2   # 10.1 s
  assert env.mod.on_pre_end_drawing("d") == "d"
  assert dlg not in env.app._nav_stack          # dismissed
  assert env.mod._dialog_open is False
  assert env.mod._closed_at == clock[0]
  env.params.put_bool.assert_not_called()       # like Cancel: no reboot
  env.cloudlog.event.assert_not_called()


def test_dialog_timeout_pops_dialog_that_is_not_on_top(env, clock):
  _open(env)
  dlg = env.dialog.return_value
  env.app._nav_stack.append("something else")
  clock[0] += 10.5
  env.mod.on_pre_end_drawing("d")
  assert env.app._nav_stack == ["main", "something else"]


def test_dialog_no_timeout_offroad(env, clock):
  env.ui.started = False
  env.mod._monitor = FakeMonitor("down", "x")
  tap(env, 1000, 20)
  env.mod.on_pre_end_drawing("d")
  dlg = env.dialog.return_value
  assert dlg in env.app._nav_stack
  env.app.mouse_events[:] = []
  clock[0] += 3600
  env.mod.on_pre_end_drawing("d")
  assert dlg in env.app._nav_stack and env.mod._dialog_open


def test_dialog_timeout_never_raises(env, clock):
  _open(env)
  clock[0] += 11
  env.app.pop_widget.side_effect = RuntimeError("ui")
  assert env.mod.on_pre_end_drawing("d") == "d"
  assert env.mod._dialog_open is False


def test_reboot_logs_event_before_do_reboot(env):
  order = []
  env.cloudlog.event.side_effect = lambda *a, **k: order.append(("event", a, k))
  env.params.put_bool.side_effect = lambda *a, **k: order.append(("put_bool", a))
  env.ui.engaged = True
  cb = _open(env)
  cb(env.result.CONFIRM)
  assert [o[0] for o in order] == ["event", "put_bool"]
  assert order[0][1] == ("c3_ssd_reboot",)
  assert order[0][2] == {"engaged": True, "started": True}
  assert order[1][1] == ("DoReboot", True)


def test_reboot_still_happens_if_logging_fails(env):
  env.cloudlog.event.side_effect = RuntimeError("log")
  cb = _open(env)
  cb(env.result.CONFIRM)
  env.params.put_bool.assert_called_once_with("DoReboot", True)


def test_cancel_logs_nothing(env):
  cb = _open(env)
  cb(env.result.CANCEL)
  env.cloudlog.event.assert_not_called()


# --- import hygiene and registration --------------------------------------

def test_module_import_has_no_ui_imports():
  with open(os.path.join(_PLUGIN_DIR, 'ssd_overlay.py')) as f:
    tree = ast.parse(f.read())
  banned = ('raylib_nb', 'fonts', 'openpilot.system.ui', 'openpilot.selfdrive.ui')
  for node in tree.body:   # module level only
    names = []
    if isinstance(node, ast.Import):
      names = [a.name for a in node.names]
    elif isinstance(node, ast.ImportFrom):
      names = [node.module or ""]
    for n in names:
      assert not n.startswith(banned), f"module-level UI import: {n}"


def test_module_imports_without_ui_modules(monkeypatch):
  for k in ('raylib_nb', 'fonts', 'openpilot.system.ui.lib.application', 'openpilot.selfdrive.ui.ui_state'):
    monkeypatch.setitem(sys.modules, k, None)   # import raises ImportError
  for k in ('openpilot', 'openpilot.common', 'openpilot.common.swaglog'):
    monkeypatch.setitem(sys.modules, k, MagicMock())
  import ssd_overlay
  importlib.reload(ssd_overlay)
  assert ssd_overlay.on_render_overlay("d", content_rect()) == "d"
  assert ssd_overlay.on_pre_end_drawing("d") == "d"


def test_plugin_json_registers_ui_hooks():
  with open(os.path.join(_PLUGIN_DIR, 'plugin.json')) as f:
    hooks = json.load(f)["hooks"]
  assert hooks["ui.render_overlay"] == {"module": "ssd_overlay", "function": "on_render_overlay", "priority": 70}
  assert hooks["ui.pre_end_drawing"] == {"module": "ssd_overlay", "function": "on_pre_end_drawing", "priority": 70}
