"""Tests for speedlimitd UI overlay — speed limit sign rendering via ui.render_overlay hook."""
import sys
import pytest
from unittest.mock import MagicMock, patch, PropertyMock


# Mock openpilot imports before importing the module under test
@pytest.fixture(autouse=True)
def mock_openpilot(monkeypatch):
  """Mock all openpilot dependencies so tests run without openpilot installed."""
  # Create mock modules for openpilot imports
  mock_modules = {}
  for mod in [
    'openpilot', 'openpilot.common',
    'openpilot.selfdrive', 'openpilot.selfdrive.ui', 'openpilot.selfdrive.ui.ui_state',
    'openpilot.system', 'openpilot.system.ui', 'openpilot.system.ui.lib',
    'openpilot.system.ui.lib.application', 'openpilot.system.ui.lib.text_measure',
  ]:
    mock_modules[mod] = MagicMock()

  # Set up specific mock behaviors
  mock_font_weight = MagicMock()
  mock_font_weight.BOLD = 'BOLD'
  mock_font_weight.MEDIUM = 'MEDIUM'
  mock_modules['openpilot.system.ui.lib.application'].FontWeight = mock_font_weight

  mock_gui_app = MagicMock()
  mock_font_bold = MagicMock(name='font_bold')
  mock_font_medium = MagicMock(name='font_medium')
  mock_gui_app.font.side_effect = lambda w: mock_font_bold if w == 'BOLD' else mock_font_medium
  mock_modules['openpilot.system.ui.lib.application'].gui_app = mock_gui_app

  # measure_text_cached returns a Vector2-like object
  mock_text_size = MagicMock()
  mock_text_size.x = 40.0
  mock_text_size.y = 30.0
  mock_modules['openpilot.system.ui.lib.text_measure'].measure_text_cached = MagicMock(return_value=mock_text_size)

  # ui_state mock with SubMaster-like sm
  mock_sm = MagicMock()
  mock_sm.recv_frame = {}
  mock_sm.__getitem__ = MagicMock(return_value=MagicMock())
  mock_ui_state = MagicMock()
  mock_ui_state.sm = mock_sm
  mock_ui_state.is_metric = True
  mock_modules['openpilot.selfdrive.ui.ui_state'].ui_state = mock_ui_state

  # Mock plugin_bus to avoid ZMQ in tests
  mock_plugin_bus = MagicMock()
  mock_pub_instance = MagicMock()
  mock_plugin_bus.PluginPub = MagicMock(return_value=mock_pub_instance)
  mock_modules['openpilot.selfdrive.plugins'] = MagicMock()
  mock_modules['openpilot.selfdrive.plugins.plugin_bus'] = mock_plugin_bus

  # Mock shared fonts module — overlay now uses fonts.get_font() instead of gui_app.font()
  mock_fonts = MagicMock()
  mock_fonts.get_font = MagicMock(side_effect=lambda w: mock_font_bold if w == 'BOLD' else mock_font_medium)
  mock_fonts.measure = mock_modules['openpilot.system.ui.lib.text_measure'].measure_text_cached
  mock_modules['fonts'] = mock_fonts

  # raylib_nb is a real module in the catpilot venv; the overlay tests want a recording mock either way
  mock_modules['raylib_nb'] = MagicMock(name='raylib_nb')

  for mod_name, mod_mock in mock_modules.items():
    monkeypatch.setitem(sys.modules, mod_name, mod_mock)

  yield {
    'gui_app': mock_gui_app,
    'font_bold': mock_font_bold,
    'font_medium': mock_font_medium,
    'plugin_bus_pub': mock_pub_instance,
    'ui_state': mock_ui_state,
    'sm': mock_sm,
    'measure_text_cached': mock_modules['openpilot.system.ui.lib.text_measure'].measure_text_cached,
    'fonts': mock_fonts,
  }


@pytest.fixture
def overlay(mock_openpilot):
  """Import ui_overlay fresh for each test (resets module-level state)."""
  import importlib
  import plugins.speedlimitd.ui_overlay as mod
  importlib.reload(mod)
  return mod


class _Rect:
  """Simple rectangle with numeric attributes (rl.Rectangle is mocked)."""
  def __init__(self, x, y, w, h):
    self.x = x; self.y = y; self.width = w; self.height = h


@pytest.fixture
def content_rect():
  return _Rect(30, 30, 1780, 1020)


class TestLazyInit:
  def test_fonts_none_before_init(self, overlay):
    assert overlay._font_bold is None
    assert overlay._font_medium is None

  def test_ensure_init_loads_fonts(self, overlay, mock_openpilot):
    overlay._ensure_init()
    assert overlay._font_bold is not None
    assert overlay._font_medium is not None

  def test_ensure_init_idempotent(self, overlay):
    overlay._ensure_init()
    overlay._ensure_init()
    assert overlay._font_bold is not None

  def test_no_ui_imports_at_module_level(self, overlay):
    """UI libs (raylib_nb, gui_app, fonts) load inside the hooks, never at import."""
    assert overlay.rl is None and overlay.gui_app is None and overlay.get_font is None


class TestStateSubscriptionsHook:
  """ui.state_subscriptions is a passthrough (speedLimitState lives on the plugin bus)."""

  def test_passthrough(self, overlay):
    services = ["modelV2", "controlsState", "deviceState"]
    assert overlay.on_state_subscriptions(services) == ["modelV2", "controlsState", "deviceState"]

  def test_returns_same_list(self, overlay):
    services = ["modelV2"]
    assert overlay.on_state_subscriptions(services) is services


def _mouse_release(x, y):
  pos = MagicMock()
  pos.x = x
  pos.y = y
  ev = MagicMock()
  ev.pos = pos
  ev.left_released = True
  return ev


def _set_state(overlay, age=0.0, **kw):
  """Install a speedLimitState as if received `age` seconds ago."""
  import time
  state = {'maxKph': 88, 'maxLabel': 'OSM', 'mode': 'speedlimitd', 'roadLimit': 80,
           'roadLabel': 'OSM', 'maxSeq': 1}
  state.update(kw)
  overlay._state = state
  overlay._state_t = time.monotonic() - age


def _texts(rl_mock):
  return [c[0][1] for c in rl_mock.draw_text_ex.call_args_list]


def _long(mock_openpilot, engaged=True, dcc=True):
  """Longitudinal state as the UI sees it: selfdrive engaged + DCC/cruise enabled."""
  mock_openpilot['ui_state'].engaged = engaged
  mock_openpilot['sm']['carState'].cruiseState.enabled = dcc


def _frame(overlay, mock_openpilot, content_rect, taps=(), cruise_set=True, engaged=True, dcc=True):
  """One UI frame: HUD hook (only when cruise is set) then the overlay hook."""
  _long(mock_openpilot, engaged, dcc)
  mock_openpilot['gui_app'].mouse_events = list(taps)
  if cruise_set:
    overlay.on_hud_set_speed_override(None, 'g', 'w', 90.0, True)
  return overlay.on_render_overlay(None, content_rect)


class TestSetSpeedText:
  def test_set_speed_text_is_max_kmh(self, overlay):
    _set_state(overlay, maxKph=88)
    assert overlay.on_hud_set_speed_override(None, 'g', 'w', 90.0, True) == {'set_speed_text': '88'}

  def test_set_speed_text_is_max_mph(self, overlay):
    _set_state(overlay, maxKph=88)   # 88 km/h = 54.7 mph
    assert overlay.on_hud_set_speed_override(None, 'g', 'w', 55.0, False) == {'set_speed_text': '55'}

  def test_manual_returns_default(self, overlay):
    """Manual mode, nothing to show (maxKph 0): the stock set speed stays."""
    _set_state(overlay, maxKph=0, maxLabel='MANUAL', mode='manual')
    assert overlay.on_hud_set_speed_override('DEFAULT', 'g', 'w', 90.0, True) == 'DEFAULT'

  def test_ui_stale_state_shows_stock(self, overlay):
    _set_state(overlay, age=1.5, maxKph=88)
    assert overlay.on_hud_set_speed_override('DEFAULT', 'g', 'w', 90.0, True) == 'DEFAULT'

  def test_no_state_shows_stock(self, overlay):
    assert overlay.on_hud_set_speed_override('DEFAULT', 'g', 'w', 90.0, True) == 'DEFAULT'


class TestLabel:
  @pytest.mark.parametrize('mode,max_label,shown', [
    ('speedlimitd', 'OSM', 'OSM'),
    ('speedlimitd', 'VISION', 'VISION'),
    ('speedlimitd', 'CURVE', 'CURVE'),
    ('speedlimitd', 'MANUAL', 'MANUAL'),
    ('manual', 'MANUAL', 'MANUAL'),
    ('manual', 'CURVE', 'CURVE'),
  ])
  def test_label_text_per_state(self, overlay, mock_openpilot, content_rect, mode, max_label, shown):
    _set_state(overlay, mode=mode, maxLabel=max_label, maxKph=70 if mode == 'speedlimitd' else 0)
    _frame(overlay, mock_openpilot, content_rect)
    assert shown in _texts(sys.modules['raylib_nb'])

  def test_manual_mode_always_manual_label(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay, mode='manual', maxLabel='OSM', maxKph=0)
    _frame(overlay, mock_openpilot, content_rect)
    assert _texts(sys.modules['raylib_nb']) == ['MANUAL']

  def test_label_centred_under_box(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay)
    _frame(overlay, mock_openpilot, content_rect)
    x, y, w, h = overlay._max_box(content_rect)
    px, py = sys.modules['raylib_nb'].Vector2.call_args_list[0][0]
    assert px == pytest.approx(x + w / 2 - 40.0 / 2)   # measure mock width = 40
    assert py > y + h

  def test_stale_draws_nothing_no_label(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay, age=1.2)
    _frame(overlay, mock_openpilot, content_rect)
    assert sys.modules['raylib_nb'].draw_text_ex.call_count == 0


class TestMaxBoxGeometry:
  """Mirrors hud_renderer._draw_set_speed (catpilot rebase/v1.0)."""

  def test_metric(self, overlay, mock_openpilot, content_rect):
    overlay._ensure_init()
    mock_openpilot['ui_state'].is_metric = True
    assert overlay._max_box(content_rect) == (30 + 60 + (172 - 200) // 2, 30 + 45, 200, 204)

  def test_imperial(self, overlay, mock_openpilot, content_rect):
    overlay._ensure_init()
    mock_openpilot['ui_state'].is_metric = False
    assert overlay._max_box(content_rect) == (30 + 60, 30 + 45, 172, 204)


class TestTap:
  def _center(self, overlay, content_rect):
    x, y, w, h = overlay._max_box(content_rect)
    return x + w / 2, y + h / 2

  def test_tap_inside_max_box_sends_set_mode(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay, mode='speedlimitd')
    overlay._ensure_init()
    _frame(overlay, mock_openpilot, content_rect, taps=[_mouse_release(*self._center(overlay, content_rect))])
    mock_openpilot['plugin_bus_pub'].send.assert_called_once_with({'action': 'set_mode', 'mode': 'manual'})

  def test_tap_in_manual_sends_speedlimitd(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay, mode='manual', maxKph=0, maxLabel='MANUAL')
    overlay._ensure_init()
    _frame(overlay, mock_openpilot, content_rect, taps=[_mouse_release(*self._center(overlay, content_rect))])
    mock_openpilot['plugin_bus_pub'].send.assert_called_once_with({'action': 'set_mode', 'mode': 'speedlimitd'})

  def test_publishes_only_on_ui_mode_topic(self, overlay, mock_openpilot):
    overlay._ensure_init()
    topics = [c[0][0] for c in sys.modules['openpilot.selfdrive.plugins.plugin_bus'].PluginPub.call_args_list]
    assert topics == ['speedlimit_mode_cmd_ui']

  def test_tap_outside_ignored(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay)
    overlay._ensure_init()
    x, y, w, h = overlay._max_box(content_rect)
    for px, py in [(800, 600), (x - 2, y + h / 2), (x + w + 2, y + h / 2), (x + w / 2, y + h + 2)]:
      _frame(overlay, mock_openpilot, content_rect, taps=[_mouse_release(px, py)])
    mock_openpilot['plugin_bus_pub'].send.assert_not_called()

  def test_tap_on_stale_state_ignored(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay, age=2.0)
    overlay._ensure_init()
    _frame(overlay, mock_openpilot, content_rect, taps=[_mouse_release(*self._center(overlay, content_rect))])
    mock_openpilot['plugin_bus_pub'].send.assert_not_called()

  def test_press_without_release_ignored(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay)
    overlay._ensure_init()
    ev = _mouse_release(*self._center(overlay, content_rect))
    ev.left_released = False
    _frame(overlay, mock_openpilot, content_rect, taps=[ev])
    mock_openpilot['plugin_bus_pub'].send.assert_not_called()

  def test_tap_zone_registered(self, overlay, mock_openpilot, content_rect, monkeypatch):
    zones = MagicMock()
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.onroad', MagicMock())
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.onroad.overlay_zones', zones)
    _set_state(overlay)
    _frame(overlay, mock_openpilot, content_rect)
    zones.register_rect_zone.assert_called_once_with(*overlay._max_box(content_rect))


class TestDisengaged:
  """Cruise not set (no HUD hook call this frame): the stock '-' box shows untouched."""

  @pytest.mark.parametrize('kw', [
    {},
    {'maxLabel': 'CURVE', 'maxKph': 40},
    {'mode': 'manual', 'maxKph': 0, 'maxLabel': 'MANUAL'},
  ])
  def test_disengaged_draws_nothing(self, overlay, mock_openpilot, content_rect, kw):
    _set_state(overlay, **kw)
    _frame(overlay, mock_openpilot, content_rect, cruise_set=False)
    rl_mock = sys.modules['raylib_nb']
    assert rl_mock.draw_text_ex.call_count == 0          # no label, no dimmed number
    assert rl_mock.draw_rectangle_rounded.call_count == 0  # no patch over the stock '-'
    assert rl_mock.draw_circle.call_count == 0

  def test_disengaged_tap_publishes_nothing(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay)
    overlay._ensure_init()
    x, y, w, h = overlay._max_box(content_rect)
    _frame(overlay, mock_openpilot, content_rect, taps=[_mouse_release(x + w / 2, y + h / 2)], cruise_set=False)
    mock_openpilot['plugin_bus_pub'].send.assert_not_called()

  def test_disengaged_registers_no_tap_zone(self, overlay, mock_openpilot, content_rect, monkeypatch):
    zones = MagicMock()
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.onroad', MagicMock())
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.onroad.overlay_zones', zones)
    _set_state(overlay)
    _frame(overlay, mock_openpilot, content_rect, cruise_set=False)
    zones.register_rect_zone.assert_not_called()

  def test_no_dimmed_path_left(self, overlay):
    assert not hasattr(overlay, '_draw_dimmed_max')

  def test_engaged_draws_label_only(self, overlay, mock_openpilot, content_rect):
    """With cruise set the stock box shows MAX through the hook; only the label is ours."""
    _set_state(overlay, maxKph=88)
    _frame(overlay, mock_openpilot, content_rect, cruise_set=True)
    assert _texts(sys.modules['raylib_nb']) == ['OSM']
    assert sys.modules['raylib_nb'].draw_rectangle_rounded.call_count == 0

  def test_engaged_curve_label(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay, maxLabel='CURVE', maxKph=40)
    _frame(overlay, mock_openpilot, content_rect, cruise_set=True)
    assert _texts(sys.modules['raylib_nb']) == ['CURVE']

  def test_engaged_label_full_alpha(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay)
    rl_mock = sys.modules['raylib_nb']
    rl_mock.Color = MagicMock(side_effect=lambda r, g, b, a: (r, g, b, a))
    _frame(overlay, mock_openpilot, content_rect, cruise_set=True)
    assert rl_mock.draw_text_ex.call_args_list[0][0][5] == (255, 255, 255, 255)

  def test_cruise_flag_is_per_frame(self, overlay, mock_openpilot, content_rect):
    """A frame with cruise set must not leak 'cruise set' into the next frame."""
    _set_state(overlay)
    _frame(overlay, mock_openpilot, content_rect, cruise_set=True)
    sys.modules['raylib_nb'].draw_text_ex.reset_mock()
    _frame(overlay, mock_openpilot, content_rect, cruise_set=False)
    assert sys.modules['raylib_nb'].draw_text_ex.call_count == 0


class TestNotLongitudinal:
  """Engaged without DCC (BMW LKA mode: openpilot steers, the driver owns speed) and a
  disengaged car with a leftover set speed: the stock box must show '-', no label, no tap.
  Signal: ui_state.engaged and carState.cruiseState.enabled (true exactly when DCC /
  openpilot controls speed; unlike carControl.longActive it survives a gas press)."""

  CASES = [dict(engaged=True, dcc=False),   # LKA mode
           dict(engaged=False, dcc=False),  # disengaged, set speed left over
           dict(engaged=False, dcc=True)]

  @pytest.mark.parametrize('kw', CASES)
  def test_hook_shows_dash_not_max(self, overlay, mock_openpilot, kw):
    _set_state(overlay, maxKph=88)
    _long(mock_openpilot, **kw)
    out = overlay.on_hud_set_speed_override(None, 'g', 'w', 90.0, True)
    assert out['set_speed_text'] == '\u2013'

  def test_hook_dash_uses_stock_disabled_colors(self, overlay, mock_openpilot, monkeypatch):
    hud = MagicMock()
    hud.COLORS.GREY, hud.COLORS.DARK_GREY, hud.CRUISE_DISABLED_CHAR = 'GREY', 'DARK', '\u2013'
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.onroad', MagicMock())
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.onroad.hud_renderer', hud)
    _set_state(overlay)
    _long(mock_openpilot, engaged=True, dcc=False)
    out = overlay.on_hud_set_speed_override(None, 'g', 'w', 90.0, True)
    assert out == {'set_speed_text': '\u2013', 'max_color': 'GREY', 'set_speed_color': 'DARK'}

  def test_hook_stale_state_stays_stock_even_in_lka(self, overlay, mock_openpilot):
    _set_state(overlay, age=2.0)
    _long(mock_openpilot, engaged=True, dcc=False)
    assert overlay.on_hud_set_speed_override('DEFAULT', 'g', 'w', 90.0, True) == 'DEFAULT'

  def test_hook_active_longitudinal_unchanged(self, overlay, mock_openpilot):
    _set_state(overlay, maxKph=88)
    _long(mock_openpilot, engaged=True, dcc=True)
    assert overlay.on_hud_set_speed_override(None, 'g', 'w', 90.0, True) == {'set_speed_text': '88'}

  @pytest.mark.parametrize('kw', CASES)
  def test_overlay_draws_nothing(self, overlay, mock_openpilot, content_rect, kw):
    _set_state(overlay, maxLabel='CURVE', maxKph=40)
    _frame(overlay, mock_openpilot, content_rect, cruise_set=True, **kw)
    rl_mock = sys.modules['raylib_nb']
    assert rl_mock.draw_text_ex.call_count == 0
    assert rl_mock.draw_rectangle_rounded.call_count == 0

  @pytest.mark.parametrize('kw', CASES)
  def test_tap_publishes_nothing(self, overlay, mock_openpilot, content_rect, kw):
    _set_state(overlay)
    overlay._ensure_init()
    x, y, w, h = overlay._max_box(content_rect)
    _frame(overlay, mock_openpilot, content_rect, taps=[_mouse_release(x + w / 2, y + h / 2)],
           cruise_set=True, **kw)
    mock_openpilot['plugin_bus_pub'].send.assert_not_called()

  def test_gas_press_keeps_max(self, overlay, mock_openpilot, content_rect):
    """DCC stays enabled under a gas press, so MAX and its label stay."""
    _set_state(overlay)
    _frame(overlay, mock_openpilot, content_rect, engaged=True, dcc=True)
    assert _texts(sys.modules['raylib_nb']) == ['OSM']


class TestNoSign:
  def test_no_sign_drawn(self, overlay, mock_openpilot, content_rect):
    _set_state(overlay)
    _frame(overlay, mock_openpilot, content_rect, cruise_set=False)
    assert sys.modules['raylib_nb'].draw_circle.call_count == 0

  def test_sign_code_removed(self, overlay):
    for name in ('_draw_speed_limit_sign', '_show_sign_enabled', '_sign_geometry',
                 '_source_label', 'SPEED_SIGN_RADIUS_METRIC'):
      assert not hasattr(overlay, name), name

  def test_param_removed_from_plugin_json(self):
    import json
    import pathlib
    cfg = json.loads((pathlib.Path(__file__).parent.parent / 'plugin.json').read_text())
    assert 'ShowSpeedLimitSign' not in cfg.get('params', {})


class TestCurveSpeedToggleRow:
  """ui.vehicle_settings: "Curve Speed (speedlimitd)" toggle in the Driving panel."""

  @pytest.fixture
  def row(self, overlay, monkeypatch, tmp_path):
    import config
    monkeypatch.setattr(config, 'PLUGINS_RUNTIME_DIR', str(tmp_path))
    (tmp_path / 'speedlimitd' / 'data').mkdir(parents=True)
    built = []
    list_view = MagicMock()
    list_view.toggle_item = lambda title, desc, state, callback=None, **kw: (
      built.append({'title': title, 'desc': desc, 'state': state, 'callback': callback}) or built[-1])
    monkeypatch.setitem(sys.modules, 'openpilot.system.ui.widgets', MagicMock())
    monkeypatch.setitem(sys.modules, 'openpilot.system.ui.widgets.list_view', list_view)
    overlay._data = tmp_path / 'speedlimitd' / 'data'
    return overlay

  def _items(self, row, brand='bmw'):
    return row.on_vehicle_settings([], MagicMock(brand=brand))

  def test_row_present_default_on(self, row):
    items = self._items(row)
    assert [i['title'] for i in items] == ['Curve Speed (speedlimitd)']
    assert items[0]['state'] is True

  def test_row_for_every_brand(self, row):
    assert len(self._items(row, brand='toyota')) == 1

  def test_row_reflects_stored_off(self, row):
    (row._data / 'CurveSpeedEnabled').write_text('0')
    assert self._items(row)[0]['state'] is False

  def test_callback_writes_the_plugin_param_file(self, row):
    item = self._items(row)[0]
    item['callback'](False)
    assert (row._data / 'CurveSpeedEnabled').read_text() == '0'
    item['callback'](True)
    assert (row._data / 'CurveSpeedEnabled').read_text() == '1'

  def test_existing_items_are_kept(self, row):
    out = row.on_vehicle_settings(['x'], MagicMock(brand='bmw'))
    assert out[0] == 'x' and len(out) == 2

  def test_description_names_both_owners(self, row):
    d = self._items(row)[0]['desc']
    assert 'speedlimitd' in d and 'CurveSpeed' in d
