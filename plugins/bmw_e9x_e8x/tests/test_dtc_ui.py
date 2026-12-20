"""Tests for dtc_ui.py: icon/page state (pure), page open/close logic, and a render smoke test.

The pure functions need no UI modules. The render tests stub raylib_nb, gui_app, ui_state and the
widgets (pattern of c3_compat/tests/test_ssd_overlay.py).
"""
import importlib
import importlib.util
import json
import os
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

import dtc_ui

BOOT = 'boot-abc'
START, NOW = 1000.0, 1300.0
SCAN = 1010.0


def mod(addr, name, reply='ok', codes=()):
  return {'addr': addr, 'name': name, 'reply': reply, 'codes': [{'code': c, 'status': s} for c, s in codes]}


def modules(over=None):
  over = over or {}
  base = {0x12: mod(0x12, 'DME'), 0x17: mod(0x17, 'EKP'), 0x18: mod(0x18, 'EGS'), 0x29: mod(0x29, 'DSC')}
  base.update(over)
  return [base[a] for a in sorted(base)]


def write_scan(d, mods=None, skipped=None, tx_rejected=0, boot=BOOT, scan_mono=SCAN, clear=(), **extra):
  doc = {'version': 1, 'boot_id': boot, 'scan_mono': scan_mono, 'skipped': skipped, 'tx_rejected': tx_rejected,
         'modules': modules() if mods is None else mods, 'clear': list(clear)}
  doc.update(extra)
  (d / 'dtc.json').write_text(json.dumps(doc))


@pytest.fixture
def d(tmp_path):
  p = tmp_path / 'data'
  p.mkdir()
  return p


def state(d):
  return dtc_ui.load_state(str(d), BOOT, START, NOW)


# -- load_state ----------------------------------------------------------------

def test_missing_file_has_no_icon_not_run_yet(d):
  s = state(d)
  assert s['colour'] is None and s['reason'] == 'not run yet'
  assert s['age_s'] is None and s['modules'] == []


def test_truncated_json_has_no_icon(d):
  (d / 'dtc.json').write_text('{"version": 1, "boot_id": "boot-abc", "mod')
  s = state(d)
  assert s['colour'] is None and s['modules'] == []


@pytest.mark.parametrize('doc', [
  '[1, 2]', '{"version": 2}', '{"version": 1}',
  json.dumps({'version': 1, 'boot_id': BOOT, 'scan_mono': SCAN, 'skipped': 'bogus', 'tx_rejected': 0, 'modules': [], 'clear': []}),
  json.dumps({'version': 1, 'boot_id': BOOT, 'scan_mono': SCAN, 'skipped': None, 'tx_rejected': 0, 'modules': [{'addr': 'x'}], 'clear': []}),
  json.dumps({'version': 1, 'boot_id': BOOT, 'scan_mono': SCAN, 'skipped': None, 'tx_rejected': 0,
              'modules': [{'addr': 41, 'name': 'DSC', 'reply': 'ok', 'codes': [{'code': 5}]}], 'clear': []}),
  json.dumps({'version': 1, 'boot_id': BOOT, 'scan_mono': 'now', 'skipped': None, 'tx_rejected': 0, 'modules': [], 'clear': []}),
])
def test_wrong_schema_has_no_icon_never_raises(d, doc):
  (d / 'dtc.json').write_text(doc)
  assert state(d)['colour'] is None


def test_scan_older_than_start_has_no_icon(d):
  write_scan(d, scan_mono=START - 5)
  s = state(d)
  assert s['colour'] is None and s['modules'] == []


def test_other_boot_id_has_no_icon(d):
  write_scan(d, boot='other')
  assert state(d)['colour'] is None


def test_scan_in_the_future_has_no_icon(d):
  write_scan(d, scan_mono=NOW + 1)
  assert state(d)['colour'] is None


def test_scan_exactly_at_start_counts(d):
  write_scan(d, scan_mono=START)
  assert state(d)['colour'] is None


def test_all_no_reply_has_no_icon_no_module_answered(d):
  write_scan(d, mods=[mod(a, n, 'no_reply') for a, n in ((0x12, 'DME'), (0x17, 'EKP'), (0x18, 'EGS'), (0x29, 'DSC'))])
  s = state(d)
  assert s['colour'] is None and s['reason'] == 'no module answered'


def test_panda_rejected_reason(d):
  write_scan(d, mods=[mod(0x12, 'DME', 'no_reply'), mod(0x29, 'DSC', 'not_asked')], tx_rejected=18)
  s = state(d)
  assert s['colour'] is None
  assert 'panda rejected 18 frames' in s['reason']


def test_all_rejected_no_module_asked_has_no_icon(d):
  write_scan(d, mods=[mod(0x12, 'DME', 'no_reply')] + [mod(a, n, 'no_reply') for a, n in ((0x17, 'EKP'), (0x18, 'EGS'), (0x29, 'DSC'))],
             tx_rejected=18)
  s = state(d)
  assert s['colour'] is None and 'no module answered' in s['reason'] and 'panda rejected 18 frames' in s['reason']


def test_one_ok_rest_silent_no_codes_has_no_icon(d):
  write_scan(d, mods=modules({0x17: mod(0x17, 'EKP', 'no_reply'), 0x18: mod(0x18, 'EGS', 'no_reply'), 0x29: mod(0x29, 'DSC', 'no_reply')}))
  assert state(d)['colour'] is None


def test_moved_with_code_is_red(d):
  write_scan(d, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)]), 0x18: mod(0x18, 'EGS', 'not_asked')}), skipped='moved')
  assert state(d)['colour'] == 'red'


def test_moved_without_codes_has_no_icon_interrupted(d):
  write_scan(d, skipped='moved')
  s = state(d)
  assert s['colour'] is None and s['reason'] == 'scan interrupted'


def test_not_asked_without_codes_has_no_icon_interrupted(d):
  write_scan(d, mods=modules({0x29: mod(0x29, 'DSC', 'not_asked')}))
  s = state(d)
  assert s['colour'] is None and s['reason'] == 'scan interrupted'


@pytest.mark.parametrize('skipped', ['tester_present', 'moving', 'no_speed'])
def test_skipped_before_scan_has_no_icon_with_reason(d, skipped):
  write_scan(d, mods=[], skipped=skipped)
  s = state(d)
  assert s['colour'] is None and s['reason']
  assert skipped != 'tester_present' or 'tester' in s['reason']


def test_codes_found_before_a_mid_scan_tester_still_show_red(d):
  write_scan(d, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)]), 0x18: mod(0x18, 'EGS', 'not_asked')}),
             skipped='tester_present')
  assert state(d)['colour'] == 'red'


def test_codes_present_is_red_no_codes_no_icon(d):
  write_scan(d, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)])}))
  s = state(d)
  assert s['colour'] == 'red' and s['age_s'] == NOW - SCAN
  write_scan(d)
  s = state(d)
  assert s['colour'] is None and len(s['modules']) == 4


def test_request_file_makes_it_yellow_regardless(d):
  dtc_ui.write_clear_request(str(d), [{'addr': 41, 'codes': ['5E20']}])
  s = state(d)  # no dtc.json at all
  assert s['colour'] == 'yellow' and s['queued'] is True
  write_scan(d, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)])}))
  s = state(d)
  assert s['colour'] == 'yellow' and s['queued'] is True and len(s['modules']) == 4
  write_scan(d)
  assert state(d)['colour'] == 'yellow'


def test_write_clear_request_content_and_atomic(d):
  dtc_ui.write_clear_request(str(d), [{'addr': 41, 'codes': ['5E20']}])
  assert json.loads((d / 'dtc_clear_request.json').read_text()) == {'modules': [{'addr': 41, 'codes': ['5E20']}]}
  assert sorted(os.listdir(d)) == ['dtc_clear_request.json']  # no .tmp left


def test_write_clear_request_is_accepted_by_the_scan(d):
  import dtc_scan
  dtc_ui.write_clear_request(str(d), [{'addr': 0x29, 'codes': ['5E20', 'D34D']}])
  assert dtc_scan._load_request(str(d / 'dtc_clear_request.json')) == [(0x29, ['5E20', 'D34D'])]


def test_clear_results_are_loaded(d):
  write_scan(d, clear=[{'addr': 0x29, 'name': 'DSC', 'before': [{'code': '5E20', 'status': 36}], 'result': 'ok'}])
  assert state(d)['clear'][0]['result'] == 'ok'


# -- page logic ----------------------------------------------------------------

def test_clear_enabled_only_red_and_standstill():
  assert dtc_ui.clear_enabled('red', True) is True
  assert dtc_ui.clear_enabled('red', False) is False
  for c in (None, 'yellow'):
    assert dtc_ui.clear_enabled(c, True) is False


def test_may_open_only_at_standstill():
  assert dtc_ui.may_open(True) is True and dtc_ui.may_open(False) is False


def test_should_close():
  assert dtc_ui.should_close(True, 0.0, 100.0, 105.0) is False
  assert dtc_ui.should_close(True, 0.6, 100.0, 101.0) is True      # drove off
  assert dtc_ui.should_close(True, 0.5, 100.0, 101.0) is False     # exactly 0.5 is still stopped
  assert dtc_ui.should_close(True, 0.0, 100.0, 110.0) is True      # 10 s
  assert dtc_ui.should_close(True, 0.0, 100.0, 109.9) is False
  assert dtc_ui.should_close(False, 0.0, 100.0, 100.1) is True     # started turned False


def test_age_text():
  assert dtc_ui.age_text(None) == ''
  assert dtc_ui.age_text(20) == 'Scanned just now'
  assert dtc_ui.age_text(180) == 'Scanned 3 min ago'


def test_row_format():
  assert dtc_ui.format_row('DSC', 0x29, '5E20', 0x24) == 'DSC (0x29)   5E20   status 0x24'


def test_build_lines_red_with_pending_and_no_reply(d):
  write_scan(d, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)]), 0x17: mod(0x17, 'EKP', 'no_reply')}),
             clear=[{'addr': 0x12, 'name': 'DME', 'before': [], 'result': 'refused:0x22'}])
  dtc_ui.write_clear_request(str(d), [{'addr': 0x12, 'codes': ['1234']}])
  lines = dtc_ui.build_lines(state(d))
  kinds = [k for k, _ in lines]
  assert kinds[0] == 'pending' and 'cycle the ignition' in lines[0][1] and 'START without the brake' in lines[0][1]
  assert ('row', 'DSC (0x29)   5E20   status 0x24') in lines
  assert ('warn', 'No reply: EKP (0x17)') in lines
  assert any(k == 'clear' and 'DME (0x12)' in t and '0x22' in t for k, t in lines)


def test_build_lines_yellow_without_scan_result(d):
  dtc_ui.write_clear_request(str(d), [{'addr': 41, 'codes': ['5E20']}])
  lines = dtc_ui.build_lines(state(d))
  assert [k for k, _ in lines] == ['pending', 'info']


def test_codes_to_clear_only_modules_with_codes(d):
  write_scan(d, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24), ('D34D', 8)])}))
  assert dtc_ui.codes_to_clear(state(d)) == [{'addr': 0x29, 'codes': ['5E20', 'D34D']}]


def codes_state(d, **per_module):
  """A red state with n codes in each named module: codes_state(d, DME=9, DSC=1)."""
  addr = {'DME': 0x12, 'EKP': 0x17, 'EGS': 0x18, 'DSC': 0x29}
  over = {addr[n]: mod(addr[n], n, 'ok', [(f'{addr[n]:02X}{i:02X}', 1) for i in range(k)]) for n, k in per_module.items()}
  write_scan(d, mods=modules(over))
  return state(d)


MEASURE = lambda t, s: len(t) * 10


def test_plan_page_wraps_long_lines():
  st = dtc_ui._state('yellow', 'x', queued=True, modules=[])
  st['modules'] = []
  out = dtc_ui.plan_page(st, 50, 200, 10, MEASURE)
  assert [k for k, _ in out['lines']][0] == 'pending' and len(out['lines']) > 2
  assert all(len(t) * 10 <= 200 or ' ' not in t for _, t in out['lines'])


def test_plan_page_everything_fits_clears_every_module_with_codes(d):
  st = codes_state(d, DME=2, DSC=1)
  out = dtc_ui.plan_page(st, 50, 1000, 7, MEASURE)
  assert [a['addr'] for a in out['clear']] == [0x12, 0x29]
  assert [c for a in out['clear'] for c in a['codes']] == ['1200', '1201', '2900']
  assert not any('more' in t for _, t in out['lines']) and out['cut'] is False


def test_plan_page_cut_modules_are_not_cleared_and_the_line_says_so(d):
  # 4 DME + 5 DSC rows, capacity 7 -> 6 rows shown + marker: DME complete, DSC cut
  st = codes_state(d, DME=4, DSC=5)
  out = dtc_ui.plan_page(st, 50, 1000, 7, MEASURE)
  assert [a['addr'] for a in out['clear']] == [0x12]  # never DSC: its codes were not all displayed
  assert out['lines'][-1] == ('info', '... 3 more (not cleared)') and out['cut'] is True
  assert sum(k == 'row' for k, _ in out['lines']) == 6


def test_plan_page_nothing_fully_shown_clears_nothing(d):
  st = codes_state(d, DME=9, DSC=1)
  out = dtc_ui.plan_page(st, 50, 1000, 7, MEASURE)
  assert out['clear'] == []  # DME cut, DSC cut
  assert out['lines'][-1][1].endswith('(not cleared)')


def test_plan_page_cut_non_row_lines_do_not_claim_not_cleared(d):
  st = codes_state(d, DME=1)
  st['clear'] = [{'addr': 0x12, 'name': 'DME', 'before': [], 'result': 'ok'}] * 5
  out = dtc_ui.plan_page(st, 50, 1000, 3, MEASURE)
  assert out['lines'][-1][1].startswith('... ') and 'not cleared' not in out['lines'][-1][1]
  assert [a['addr'] for a in out['clear']] == [0x12]


def test_clear_confirm_text_has_the_readiness_warning():
  assert dtc_ui.confirm_text(2) == ('Clear fault codes in 2 modules at the next ignition-on? '
                                    'Clearing also resets emission readiness and may reset learned adaptations.')
  assert dtc_ui.confirm_text(1).startswith('Clear fault codes in 1 module at the next')


# -- stubbed UI ----------------------------------------------------------------

class Rect:
  def __init__(self, x, y, w, h):
    self.x, self.y, self.width, self.height = x, y, w, h


class FakeRl:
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


class FakeWidget:
  def __init__(self):
    self.hidden = False

  def render(self, rect):
    self._render(rect)

  def show_event(self):
    pass

  def hide_event(self):
    self.hidden = True

  def set_enabled(self, v):
    pass


class FakeButton:
  def __init__(self, text, callback=None, button_style=None):
    self.text, self.callback, self.rects = text, callback, []

  def render(self, rect):
    self.rects.append(rect)


class FakeDialog:
  def __init__(self, text, confirm_text, cancel_text=None, rich=False, callback=None):
    self.text, self.confirm_text, self.callback = text, confirm_text, callback


class FakeApp:
  def __init__(self):
    self.width, self.height = 2160, 1080
    self.mouse_events = []
    self._nav_stack = ['home']

  def push_widget(self, w):
    self._nav_stack.append(w)

  def pop_widget(self, idx=None):
    if len(self._nav_stack) < 2:
      return
    i = len(self._nav_stack) - 1 if idx is None else idx
    w = self._nav_stack.pop(i)
    if hasattr(w, 'hide_event'):
      w.hide_event()

  def widget_in_stack(self, w):
    return w in self._nav_stack


@pytest.fixture
def env(monkeypatch, tmp_path):
  rl = FakeRl()
  app = FakeApp()
  ui = SimpleNamespace(started=True, sm={
    'carState': SimpleNamespace(standstill=True, vEgo=0.0),
    'deviceState': SimpleNamespace(startedMonoTime=int(START * 1e9)),
  })
  zones = SimpleNamespace(register_rect_zone=MagicMock(name='register_rect_zone'))
  dres = SimpleNamespace(CONFIRM='CONFIRM', CANCEL='CANCEL')
  fonts = SimpleNamespace(get_font=MagicMock(return_value=object()),
                          measure=lambda font, text, size: SimpleNamespace(x=len(text) * size * 0.55, y=size))
  mods = {
    'raylib_nb': rl, 'fonts': fonts,
    'openpilot': MagicMock(), 'openpilot.common': MagicMock(), 'openpilot.common.swaglog': MagicMock(),
    'openpilot.system': MagicMock(), 'openpilot.system.ui': MagicMock(), 'openpilot.system.ui.lib': MagicMock(),
    'openpilot.system.ui.lib.application': SimpleNamespace(gui_app=app, FontWeight=SimpleNamespace(SEMI_BOLD='SB', BOLD='B')),
    'openpilot.selfdrive': MagicMock(), 'openpilot.selfdrive.ui': MagicMock(),
    'openpilot.selfdrive.ui.ui_state': SimpleNamespace(ui_state=ui),
    'openpilot.selfdrive.ui.onroad': MagicMock(), 'openpilot.selfdrive.ui.onroad.overlay_zones': zones,
    'openpilot.system.ui.widgets': SimpleNamespace(Widget=FakeWidget, DialogResult=dres),
    'openpilot.system.ui.widgets.button': SimpleNamespace(Button=FakeButton, ButtonStyle=SimpleNamespace(DANGER=2)),
    'openpilot.system.ui.widgets.confirm_dialog': SimpleNamespace(ConfirmDialog=FakeDialog),
  }
  for k, v in mods.items():
    monkeypatch.setitem(sys.modules, k, v)
  m = importlib.reload(dtc_ui)
  data = tmp_path / 'ddata'
  data.mkdir()
  (data / 'DtcScan').write_text('1')
  monkeypatch.setattr(m, '_DATA_DIR', str(data))
  monkeypatch.setattr(m, '_boot_id', lambda: BOOT)
  monkeypatch.setattr(m.time, 'monotonic', lambda: NOW)
  m._cache['key'] = None
  yield SimpleNamespace(m=m, rl=rl, app=app, ui=ui, zones=zones, data=data, dres=dres)
  if sys.modules.get('dtc_ui') is dtc_ui:
    importlib.reload(dtc_ui)


def content_rect():
  return Rect(30, 30, 2160 - 60, 1080 - 60)


def temps_rect():
  return Rect(1900, 940, 200, 110)


def tap_icon(env, temps=None):
  x, y, w, h = env.m.icon_rect(content_rect(), temps)
  env.app.mouse_events = [SimpleNamespace(left_released=True, pos=SimpleNamespace(x=x + w / 2, y=y + h / 2))]


def test_icon_geometry_left_of_temps_bottom_aligned():
  x, y, w, h = dtc_ui.icon_rect(content_rect(), temps_rect())
  assert (w, h) == (110, 110)  # as tall as the temperature block's background
  assert x + w == 1900 - 20
  assert y + h == 940 + 110


def test_icon_diameter_follows_the_temperature_block_height():
  for height in (110, 160, 175):
    x, y, w, h = dtc_ui.icon_rect(content_rect(), Rect(1900, 1000 - height, 200, height))
    assert w == h == height and y + h == 1000 and x + w == 1880


def test_icon_geometry_without_temps_block():
  x, y, w, h = dtc_ui.icon_rect(content_rect(), None)
  assert (w, h) == (144, 144)  # fixed size when the block is hidden
  assert x + w == 2112 and y + h == 1020  # where the block's background would end


def test_icon_is_drawn_at_the_rect_size_and_the_tap_zone_follows(env):
  red_scan(env)
  env.m.draw(content_rect(), temps_rect())
  x, y, w, h = env.m.icon_rect(content_rect(), temps_rect())
  assert env.zones.register_rect_zone.call_args[0] == (x, y, 110, 110)
  assert env.rl.draw_circle.call_args[0][2] == 55   # radius = half the block height
  env.zones.register_rect_zone.reset_mock()
  env.rl.draw_circle.reset_mock()
  env.m.draw(content_rect(), None)
  assert env.zones.register_rect_zone.call_args[0][2:] == (144, 144)
  assert env.rl.draw_circle.call_args[0][2] == 72


def test_tap_just_inside_the_big_icon_opens_the_page(env):
  red_scan(env)
  x, y, w, h = env.m.icon_rect(content_rect(), temps_rect())
  env.app.mouse_events = [SimpleNamespace(left_released=True, pos=SimpleNamespace(x=x + 3, y=y + 3))]
  env.m.draw(content_rect(), temps_rect())
  assert len(env.app._nav_stack) == 2


@pytest.mark.parametrize('colour', ['red', 'yellow'])
@pytest.mark.parametrize('temps', [None, 'rect'])
def test_draw_never_raises_for_each_colour_and_registers_zone(env, monkeypatch, colour, temps):
  s = dtc_ui._state(colour, 'because', modules=[], queued=colour == 'yellow')
  monkeypatch.setattr(env.m, 'load_state', lambda *a, **k: s)
  assert env.m.draw(content_rect(), temps_rect() if temps else None) is None
  assert env.zones.register_rect_zone.call_count == 1
  assert env.rl.draw_circle.called and env.rl.draw_ring.called


@pytest.mark.parametrize('temps', [None, 'rect'])
def test_no_icon_no_zone_no_page_when_colour_is_none(env, monkeypatch, temps):
  s = dtc_ui._state(None, 'no fault codes', modules=[mod(0x29, 'DSC')])
  monkeypatch.setattr(env.m, 'load_state', lambda *a, **k: s)
  tap_icon(env, temps_rect() if temps else None)
  assert env.m.draw(content_rect(), temps_rect() if temps else None) is None
  assert not env.rl.draw_circle.called and not env.rl.draw_ring.called
  assert not env.zones.register_rect_zone.called
  assert env.app._nav_stack == ['home'] and env.m._page is None


@pytest.mark.parametrize('scan', ['missing', 'green', 'interrupted', 'no_answer'])
def test_real_scan_files_without_codes_draw_nothing(env, scan):
  if scan == 'green':
    write_scan(env.data)
  elif scan == 'interrupted':
    write_scan(env.data, skipped='moved')
  elif scan == 'no_answer':
    write_scan(env.data, mods=[mod(a, n, 'no_reply') for a, n in ((0x12, 'DME'), (0x29, 'DSC'))], tx_rejected=3)
  env.m._cache['key'] = None
  env.m.draw(content_rect(), None)
  assert not env.rl.draw_circle.called and not env.zones.register_rect_zone.called


def test_draw_hidden_when_toggle_off(env):
  (env.data / 'DtcScan').write_text('0')
  env.m.draw(content_rect(), None)
  assert not env.rl.draw_circle.called and not env.zones.register_rect_zone.called


def test_draw_swallows_everything(env, monkeypatch):
  monkeypatch.setattr(env.m, 'load_state', MagicMock(side_effect=RuntimeError('boom')))
  assert env.m.draw(content_rect(), None) is None


def red_scan(env):
  write_scan(env.data, scan_mono=SCAN, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)]),
                                                         0x12: mod(0x12, 'DME', 'ok', [('AAAA', 1)]),
                                                         0x17: mod(0x17, 'EKP', 'no_reply')}))
  env.m._cache['key'] = None


def test_tap_at_standstill_opens_page_and_zone_is_registered(env):
  red_scan(env)
  tap_icon(env)
  env.m.draw(content_rect(), None)
  assert len(env.app._nav_stack) == 2 and env.m._page is env.app._nav_stack[1]
  assert env.zones.register_rect_zone.call_count == 1


def test_tap_while_moving_does_nothing(env):
  red_scan(env)
  env.ui.sm['carState'].standstill = False
  tap_icon(env)
  env.m.draw(content_rect(), None)
  assert env.app._nav_stack == ['home'] and env.m._page is None


def test_tap_outside_does_nothing(env):
  red_scan(env)
  env.app.mouse_events = [SimpleNamespace(left_released=True, pos=SimpleNamespace(x=5, y=5))]
  env.m.draw(content_rect(), None)
  assert env.app._nav_stack == ['home']


def render_page(env):
  tap_icon(env)
  env.m.draw(content_rect(), None)
  env.app.mouse_events = []
  page = env.app._nav_stack[1]
  page.render(Rect(0, 0, 2160, 1080))
  return page


def test_page_renders_for_each_colour(env, monkeypatch):
  for colour in ('red', 'yellow'):
    env.m._mark_closed()
    env.app._nav_stack[:] = ['home']
    env.m._closed_at = -1e9
    s = dtc_ui._state(colour, 'because', modules=[mod(0x29, 'DSC', 'ok', [('5E20', 0x24)])],
                      queued=colour == 'yellow', scan_mono=SCAN)
    monkeypatch.setattr(env.m, 'load_state', lambda *a, s=s, **k: s)
    env.m._cache['key'] = None
    page = render_page(env)
    assert page._ignore_btn.rects, colour
    assert bool(page._clear_btn.rects) == (colour == 'red'), colour


def test_page_has_only_ignore_when_not_at_standstill(env, monkeypatch):
  red_scan(env)
  page = render_page(env)
  assert page._clear_btn.rects and len(page._ignore_btn.rects) == 1
  page._clear_btn.rects.clear()
  env.ui.sm['carState'].standstill = False
  page.render(Rect(0, 0, 2160, 1080))
  assert not page._clear_btn.rects


def test_ignore_pops_and_remembers_nothing(env):
  red_scan(env)
  page = render_page(env)
  page._ignore_btn.callback()
  assert env.app._nav_stack == ['home'] and env.m._page is None
  assert not (env.data / 'dtc_clear_request.json').exists()


def test_clear_confirmation_writes_request_and_closes(env):
  red_scan(env)
  page = render_page(env)
  page._clear_btn.callback()
  dialog = env.app._nav_stack[-1]
  assert isinstance(dialog, FakeDialog)
  assert dialog.text == dtc_ui.confirm_text(2) and dialog.confirm_text == 'Clear'
  assert 'emission readiness' in dialog.text and 'learned adaptations' in dialog.text
  assert not (env.data / 'dtc_clear_request.json').exists()  # nothing before the confirmation
  env.app.pop_widget()  # ConfirmDialog pops itself before its callback
  dialog.callback(env.dres.CONFIRM)
  req = json.loads((env.data / 'dtc_clear_request.json').read_text())
  assert sorted((m['addr'], tuple(m['codes'])) for m in req['modules']) == [(0x12, ('AAAA',)), (0x29, ('5E20',))]
  assert env.app._nav_stack == ['home'] and env.m._page is None
  assert env.m._current_state(env.ui)['colour'] == 'yellow'


def test_clear_cancel_keeps_the_page_and_writes_nothing(env):
  red_scan(env)
  page = render_page(env)
  page._clear_btn.callback()
  dialog = env.app._nav_stack[-1]
  env.app.pop_widget()
  dialog.callback(env.dres.CANCEL)
  assert env.app._nav_stack == ['home', page]
  assert not (env.data / 'dtc_clear_request.json').exists()


def test_clear_button_ignored_when_not_red_or_moving(env):
  red_scan(env)
  page = render_page(env)
  env.ui.sm['carState'].standstill = False
  page._clear_btn.callback()
  assert env.app._nav_stack == ['home', page]


def test_singular_module_text(env):
  write_scan(env.data, mods=modules({0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)])}))
  env.m._cache['key'] = None
  page = render_page(env)
  page._clear_btn.callback()
  assert env.app._nav_stack[-1].text == dtc_ui.confirm_text(1)
  assert env.app._nav_stack[-1].text.startswith('Clear fault codes in 1 module at')


def test_page_with_cut_modules_queues_only_the_fully_shown_ones(env):
  write_scan(env.data, mods=modules({0x12: mod(0x12, 'DME', 'ok', [(f'12{i:02X}', 1) for i in range(4)]),
                                     0x29: mod(0x29, 'DSC', 'ok', [(f'29{i:02X}', 1) for i in range(5)])}))
  env.m._cache['key'] = None
  page = render_page(env)
  assert page._clear_btn.rects  # DME is fully shown
  page._clear_btn.callback()
  dialog = env.app._nav_stack[-1]
  assert dialog.text == dtc_ui.confirm_text(1)
  env.app.pop_widget()
  dialog.callback(env.dres.CONFIRM)
  req = json.loads((env.data / 'dtc_clear_request.json').read_text())
  assert [m['addr'] for m in req['modules']] == [0x12]
  assert req['modules'][0]['codes'] == ['1200', '1201', '1202', '1203']


def test_page_with_no_fully_shown_module_hides_clear(env):
  write_scan(env.data, mods=modules({0x12: mod(0x12, 'DME', 'ok', [(f'12{i:02X}', 1) for i in range(9)]),
                                     0x29: mod(0x29, 'DSC', 'ok', [('5E20', 0x24)])}))
  env.m._cache['key'] = None
  page = render_page(env)
  assert page._ignore_btn.rects and not page._clear_btn.rects
  page._clear_btn.callback()  # a stray callback must not queue anything either
  assert env.app._nav_stack == ['home', page]
  assert not (env.data / 'dtc_clear_request.json').exists()


# -- auto close ----------------------------------------------------------------

def open_with_dialog(env):
  red_scan(env)
  page = render_page(env)
  page._clear_btn.callback()
  return page, env.app._nav_stack[-1]


def test_drive_off_closes_dialog_and_page_together(env):
  page, dialog = open_with_dialog(env)
  assert env.app._nav_stack == ['home', page, dialog]
  env.ui.sm['carState'].vEgo = 1.0
  env.m._auto_close(env.app, env.ui, NOW)
  assert env.app._nav_stack == ['home']
  assert env.m._page is None and env.m._dialog is None


def test_started_false_closes_both(env):
  page, dialog = open_with_dialog(env)
  env.ui.started = False
  env.m._auto_close(env.app, env.ui, NOW)
  assert env.app._nav_stack == ['home']


def test_ten_seconds_closes_page(env):
  red_scan(env)
  page = render_page(env)
  env.m._auto_close(env.app, env.ui, NOW + 9.0)
  assert env.app._nav_stack == ['home', page]
  env.m._auto_close(env.app, env.ui, NOW + 10.0)
  assert env.app._nav_stack == ['home']


def test_state_turning_none_closes_page_and_dialog(env):
  page, dialog = open_with_dialog(env)
  assert env.app._nav_stack == ['home', page, dialog]
  (env.data / 'dtc.json').unlink()  # the scan file vanishes / is replaced by a clean one
  write_scan(env.data)
  env.m._cache['key'] = None
  env.m._auto_close(env.app, env.ui, NOW)
  assert env.app._nav_stack == ['home'] and env.m._page is None


def test_state_turning_yellow_keeps_the_page(env):
  red_scan(env)
  page = render_page(env)
  dtc_ui_mod = env.m
  dtc_ui_mod.write_clear_request(str(env.data), [{'addr': 0x29, 'codes': ['5E20']}])
  env.m._auto_close(env.app, env.ui, NOW)
  assert env.app._nav_stack == ['home', page]


def test_auto_close_without_page_is_a_noop(env):
  env.m._auto_close(env.app, env.ui, NOW + 99)
  assert env.app._nav_stack == ['home']


def test_page_popped_elsewhere_is_forgotten(env):
  red_scan(env)
  page = render_page(env)
  env.app._nav_stack.remove(page)
  env.m._auto_close(env.app, env.ui, NOW)
  assert env.m._page is None


def test_pre_end_drawing_hook_closes_and_returns_default(env):
  red_scan(env)
  render_page(env)
  env.ui.sm['carState'].vEgo = 2.0
  assert env.m.on_pre_end_drawing('dflt') == 'dflt'
  assert env.app._nav_stack == ['home']


def test_pre_end_drawing_never_raises(env, monkeypatch):
  monkeypatch.setattr(env.m, '_auto_close', MagicMock(side_effect=RuntimeError('x')))
  assert env.m.on_pre_end_drawing('d') == 'd'


def test_tap_cooldown_after_close(env):
  red_scan(env)
  page = render_page(env)
  page._ignore_btn.callback()
  tap_icon(env)
  env.m.draw(content_rect(), None)  # same instant as the close: ignored
  assert env.app._nav_stack == ['home']


# -- hooks / wiring ------------------------------------------------------------

def test_plugin_json_registers_pre_end_drawing():
  hooks = json.load(open(os.path.join(_PLUGIN_DIR, 'plugin.json')))['hooks']
  assert hooks['ui.pre_end_drawing'] == {'module': 'dtc_ui', 'function': 'on_pre_end_drawing', 'priority': 50}
  assert callable(dtc_ui.on_pre_end_drawing)


def test_no_ui_imports_at_module_level():
  src = open(os.path.join(_PLUGIN_DIR, 'dtc_ui.py')).read()
  import ast
  for node in ast.parse(src).body:
    if isinstance(node, (ast.Import, ast.ImportFrom)):
      names = [a.name for a in node.names] + [getattr(node, 'module', None) or '']
      assert not any(n.startswith(('raylib', 'openpilot', 'fonts')) for n in names), names
    assert not (isinstance(node, ast.ClassDef)), 'class definitions belong inside functions'


# -- fail closed / module identity ----------------------------------------------

def test_page_render_closes_itself_on_drive_off_without_the_hook(env):
  red_scan(env)
  page = render_page(env)
  env.ui.sm['carState'].vEgo = 1.0
  page.render(Rect(0, 0, 2160, 1080))
  assert env.app._nav_stack == ['home'] and env.m._page is None


def test_page_render_closes_itself_after_ten_seconds_and_when_started_false(env):
  red_scan(env)
  page = render_page(env)
  env.m.time.monotonic = lambda: NOW + 10.0
  page.render(Rect(0, 0, 2160, 1080))
  assert env.app._nav_stack == ['home']
  env.m.time.monotonic = lambda: NOW
  env.m._closed_at = -1e9
  page = render_page(env)
  env.ui.started = False
  page.render(Rect(0, 0, 2160, 1080))
  assert env.app._nav_stack == ['home']


def test_page_render_closes_itself_when_state_turns_none(env):
  red_scan(env)
  page = render_page(env)
  write_scan(env.data)
  env.m._cache['key'] = None
  page.render(Rect(0, 0, 2160, 1080))
  assert env.app._nav_stack == ['home']


def test_page_render_exception_closes_the_page(env, monkeypatch):
  red_scan(env)
  page = render_page(env)
  monkeypatch.setattr(env.m, 'plan_page', MagicMock(side_effect=RuntimeError('boom')))
  page.render(Rect(0, 0, 2160, 1080))
  assert env.app._nav_stack == ['home'] and env.m._page is None


def _load_like_the_registry(name, fname):
  """Registry.load_plugin: spec_from_file_location(f'plugins.<id>.<module>') registered in sys.modules."""
  spec = importlib.util.spec_from_file_location(name, os.path.join(_PLUGIN_DIR, fname))
  module = importlib.util.module_from_spec(spec)
  sys.modules[name] = module
  spec.loader.exec_module(module)
  return module


def test_overlay_and_pre_end_drawing_hook_share_one_dtc_ui_module_like_the_registry(env, monkeypatch):
  """Regression (gate 2a): ui_overlay used a plain `import dtc_ui`, a SECOND module instance next to the
  registry's plugins.<id>.dtc_ui, so the registered on_pre_end_drawing never saw the open page."""
  monkeypatch.delitem(sys.modules, 'dtc_ui', raising=False)  # the registry never creates a plain 'dtc_ui'
  pid = 'plugins.bmw-e9x-e8x'
  for name in (pid + '.ui_overlay', pid + '.dtc_ui'):
    monkeypatch.delitem(sys.modules, name, raising=False)
  ov = _load_like_the_registry(pid + '.ui_overlay', 'ui_overlay.py')
  hook_mod = _load_like_the_registry(pid + '.dtc_ui', 'dtc_ui.py')
  monkeypatch.setattr(hook_mod, '_DATA_DIR', str(env.data))
  monkeypatch.setattr(hook_mod, '_boot_id', lambda: BOOT)
  monkeypatch.setattr(ov, '_is_enabled', lambda: True)
  monkeypatch.setattr(ov, '_read_temps', lambda: 88.0)
  env.ui.is_metric, env.ui.engaged, env.ui.CP = True, False, None
  red_scan(env)

  # open the page through the overlay path
  ov.on_render_overlay(None, content_rect())
  assert env.zones.register_rect_zone.called  # the icon was drawn by the registry-named module
  x, y, w, h = env.zones.register_rect_zone.call_args[0]
  env.app.mouse_events = [SimpleNamespace(left_released=True, pos=SimpleNamespace(x=x + w / 2, y=y + h / 2))]
  ov.on_render_overlay(None, content_rect())
  assert len(env.app._nav_stack) == 2
  assert 'dtc_ui' not in sys.modules  # no second instance was created by the overlay

  # the callable named by the manifest closes it
  entry = json.load(open(os.path.join(_PLUGIN_DIR, 'plugin.json')))['hooks']['ui.pre_end_drawing']
  callback = getattr(sys.modules[pid + '.' + entry['module']], entry['function'])
  assert hook_mod._page is env.app._nav_stack[1]
  env.ui.sm['carState'].vEgo = 3.0
  callback(None)
  assert env.app._nav_stack == ['home']
  assert 'dtc_ui' not in sys.modules


def _build_overlay(monkeypatch):
  rl = FakeRl()
  ui = SimpleNamespace(is_metric=True, engaged=False, sm={}, CP=None)
  fonts = SimpleNamespace(get_font=MagicMock(return_value=object()),
                          measure=lambda font, text, size: SimpleNamespace(x=len(text) * size * 0.55, y=size))
  for k, v in {'raylib_nb': rl, 'fonts': fonts,
               'openpilot.system.ui.lib.application': SimpleNamespace(FontWeight=SimpleNamespace(SEMI_BOLD='SB')),
               'openpilot.selfdrive.ui.ui_state': SimpleNamespace(ui_state=ui, UIStatus=MagicMock())}.items():
    monkeypatch.setitem(sys.modules, k, v)
  for k in ('openpilot', 'openpilot.system', 'openpilot.system.ui', 'openpilot.system.ui.lib', 'openpilot.selfdrive',
            'openpilot.selfdrive.ui'):
    monkeypatch.setitem(sys.modules, k, MagicMock())
  fake_dtc = MagicMock(name='dtc_ui')
  monkeypatch.setitem(sys.modules, 'dtc_ui', fake_dtc)
  spec = importlib.util.spec_from_file_location('bmw_dtc_test_ui_overlay', os.path.join(_PLUGIN_DIR, 'ui_overlay.py'))
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return SimpleNamespace(m=m, rl=rl, dtc=fake_dtc, ui=ui)


class TestOverlayWiring:
  """ui_overlay: the temperature block is split out and dtc_ui.draw runs on every path."""

  @pytest.fixture
  def ov(self, monkeypatch):
    return _build_overlay(monkeypatch)

  def test_temps_rect_returned_when_drawn(self, ov, monkeypatch):
    monkeypatch.setattr(ov.m, '_is_enabled', lambda: True)
    monkeypatch.setattr(ov.m, '_read_temps', lambda: 90.0)
    ov.m._ensure_init()
    r = ov.m._draw_temps(content_rect())
    assert r is not None and r.x + r.width == 2112 and r.y + r.height == 1020

  def test_temps_none_when_off_or_no_data(self, ov, monkeypatch):
    ov.m._ensure_init()
    monkeypatch.setattr(ov.m, '_is_enabled', lambda: False)
    assert ov.m._draw_temps(content_rect()) is None
    monkeypatch.setattr(ov.m, '_is_enabled', lambda: True)
    monkeypatch.setattr(ov.m, '_read_temps', lambda: None)   # no bmw_temps message received yet
    assert ov.m._draw_temps(content_rect()) is None

  @pytest.mark.parametrize('enabled,coolant', [(False, 90.0), (True, None), (True, 90.0)])
  def test_icon_drawn_on_every_path(self, ov, monkeypatch, enabled, coolant):
    monkeypatch.setattr(ov.m, '_is_enabled', lambda: enabled)
    monkeypatch.setattr(ov.m, '_read_temps', lambda: coolant)
    ov.m.on_render_overlay(None, content_rect())
    assert ov.dtc.draw.call_count == 1
    rect_arg = ov.dtc.draw.call_args[0][1]
    assert (rect_arg is not None) == (enabled and coolant is not None)

  def test_icon_failure_does_not_break_the_overlay(self, ov, monkeypatch):
    monkeypatch.setattr(ov.m, '_is_enabled', lambda: True)
    monkeypatch.setattr(ov.m, '_read_temps', lambda: 90.0)
    ov.dtc.draw.side_effect = RuntimeError('boom')
    assert ov.m.on_render_overlay(None, content_rect()) is None


class TestFuelRow:
  """ui_overlay second row = fuel consumption (L/100km, short unit L), oil temperature gone."""

  @pytest.fixture
  def ov(self, monkeypatch):
    return _build_overlay(monkeypatch)

  @staticmethod
  def _drawn(ov):
    return [c[0][1] for c in ov.rl.draw_text_ex.call_args_list]

  @staticmethod
  def _setup(ov, monkeypatch, coolant=88.0, fuel=None):
    monkeypatch.setattr(ov.m, '_is_enabled', lambda: True)
    monkeypatch.setattr(ov.m, '_read_temps', lambda: coolant)
    monkeypatch.setattr(ov.m, '_read_fuel', lambda: fuel)
    ov.m._ensure_init()

  def test_fuel_text(self, ov):
    f = ov.m.fuel_text
    assert f({'lph': 0.9, 'l100': None, 'drive_l': 0}) == "-- L"
    assert f({'lph': 5.4, 'l100': 6.24, 'drive_l': 0}) == "6.2 L"
    assert f({'lph': 30, 'l100': 250.0, 'drive_l': 0}) == "99.9 L"
    assert f(None) == "-- L"

  def test_zero_renders_value(self, ov):
    assert ov.m.fuel_text({'lph': 0.0, 'l100': 0.0, 'drive_l': 0}) == "0.0 L"

  def test_block_draws_coolant_and_fuel_not_oil(self, ov, monkeypatch):
    self._setup(ov, monkeypatch, coolant=88.0, fuel={'lph': 5.4, 'l100': 6.24, 'drive_l': 0})
    r = ov.m._draw_temps(content_rect())
    assert r is not None
    assert self._drawn(ov) == ["88°C", "6.2 L"]
    assert "96°C" not in self._drawn(ov)

  def test_rect_width_stable(self, ov, monkeypatch):
    rects = []
    for fuel in (None, {'lph': 0.9, 'l100': None, 'drive_l': 0}, {'lph': 5.4, 'l100': 6.24, 'drive_l': 0},
                 {'lph': 30, 'l100': 250.0, 'drive_l': 0}):
      self._setup(ov, monkeypatch, fuel=fuel)
      r = ov.m._draw_temps(content_rect())
      rects.append((r.x, r.y, r.width, r.height))
    assert len(set(rects)) == 1

  def test_zero_celsius_still_draws(self, ov, monkeypatch):
    self._setup(ov, monkeypatch, coolant=0.0)
    assert ov.m._draw_temps(content_rect()) is not None
    assert self._drawn(ov)[0] == "0°C"

  def test_missing_fuel_shows_dashes_and_keeps_block(self, ov, monkeypatch):
    self._setup(ov, monkeypatch, fuel=None)
    assert ov.m._draw_temps(content_rect()) is not None
    assert self._drawn(ov) == ["88°C", "-- L"]

  def test_fuel_is_right_aligned_in_the_block(self, ov, monkeypatch):
    self._setup(ov, monkeypatch, fuel={'lph': 5.4, 'l100': 6.24, 'drive_l': 0})
    ov.m._draw_temps(content_rect())
    pos = [(c[0][1], c[0][2].x) for c in ov.rl.draw_text_ex.call_args_list]
    right_edges = [x + len(t) * 64 * 0.55 for t, x in pos]
    assert right_edges[0] == pytest.approx(right_edges[1])

  def test_imperial_coolant_converted_fuel_stays_metric(self, ov, monkeypatch):
    ov.ui.is_metric = False
    self._setup(ov, monkeypatch, coolant=100.0, fuel={'lph': 5.4, 'l100': 6.24, 'drive_l': 0})
    ov.m._draw_temps(content_rect())
    assert self._drawn(ov) == ["212°F", "6.2 L"]

  def test_read_fuel_stale_after_3s(self, ov, monkeypatch):
    clock = [1000.0]
    monkeypatch.setattr(ov.m.time, 'monotonic', lambda: clock[0])
    payload = {'lph': 5.4, 'l100': 6.24, 'drive_l': 0.1}

    class Sub:
      queue = [payload]

      def drain(self, topic=None):
        return ('bmw_fuel', self.queue.pop(0)) if self.queue else None

    monkeypatch.setattr(ov.m, '_fuel_sub', Sub())
    assert ov.m._read_fuel() == payload
    clock[0] += 2.9
    assert ov.m._read_fuel() == payload
    clock[0] += 0.2
    assert ov.m._read_fuel() is None

  def test_read_temps_received_flag(self, ov, monkeypatch):
    class Sub:
      queue = [{'coolant': 0, 'oil': 0}]

      def drain(self, topic=None):
        return ('bmw_temps', self.queue.pop(0)) if self.queue else None

    monkeypatch.setattr(ov.m, '_temp_sub', Sub())
    assert ov.m._read_temps() == 0.0       # a real 0 degC reading is data, not "no data"


class TestStateTickFuelTracker:
  """on_ui_state_tick feeds the DriveFuelTracker in its own try/except, apart from the LKA status."""

  @pytest.fixture
  def ov(self, monkeypatch):
    return _build_overlay(monkeypatch)

  @staticmethod
  def _fake_fuel_drive(monkeypatch, raise_on_tick=False):
    calls = []

    class Tracker:
      def tick(self, started, payload, now):
        calls.append((started, payload, now))
        if raise_on_tick:
          raise RuntimeError('boom')

    mod = SimpleNamespace(DriveFuelTracker=Tracker)
    monkeypatch.setitem(sys.modules, 'fuel_drive', mod)
    return calls

  def test_tick_passes_started_payload_and_time(self, ov, monkeypatch):
    calls = self._fake_fuel_drive(monkeypatch)
    payload = {'lph': 5.0, 'l100': 6.0, 'drive_l': 0.5}
    monkeypatch.setattr(ov.m, '_read_fuel', lambda: payload)
    monkeypatch.setattr(ov.m.time, 'time', lambda: 1234.5)
    ov.ui.started = True
    assert ov.m.on_ui_state_tick('default', None) == 'default'
    assert calls == [(True, payload, 1234.5)]

  def test_tracker_failure_keeps_lka_status_and_the_chain(self, ov, monkeypatch):
    self._fake_fuel_drive(monkeypatch, raise_on_tick=True)
    monkeypatch.setattr(ov.m, '_read_fuel', lambda: None)
    ov.ui.started = True
    ov.ui.engaged = True
    ov.ui.CP = SimpleNamespace(flags=ov.m.STEPPER_SERVO_CAN)
    ov.ui.sm = {'carState': SimpleNamespace(cruiseState=SimpleNamespace(enabled=False))}
    assert ov.m.on_ui_state_tick('default', None) == 'default'
    assert ov.ui.status is sys.modules['openpilot.selfdrive.ui.ui_state'].UIStatus.OVERRIDE

  def test_missing_fuel_drive_module_does_not_raise(self, ov, monkeypatch):
    monkeypatch.setitem(sys.modules, 'fuel_drive', None)   # import fails
    ov.ui.started = True
    assert ov.m.on_ui_state_tick('default', None) == 'default'
