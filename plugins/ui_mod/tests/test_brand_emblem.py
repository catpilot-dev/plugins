"""Brand emblem on the onroad view: white brand icon on a 30 % black circle at the spot the experimental-mode
button used to hold (top-right of the content rect), with a ring in the driving personality's colour. A plain
overlay: no taps, no params."""
import importlib.util
import json
import os
import sys
import types

import pytest

_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_MOD_PATH = os.path.join(_DIR, 'brand_emblem.py')
_REPO = os.path.dirname(os.path.dirname(_DIR))


@pytest.fixture
def emblem():
  """A fresh module per test: it keeps the texture and the car's brand in module state."""
  spec = importlib.util.spec_from_file_location('brand_emblem_under_test', _MOD_PATH)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


class FakeRl:
  """Records what the overlay asks raylib for (raylib_nb names)."""

  def __init__(self):
    self.loaded_images = []   # paths
    self.resizes = []         # (w, h)
    self.textures = []
    self.unloaded_images = 0
    self.circles = []         # (cx, cy, radius, color)
    self.textures_drawn = []  # (texture, x, y, tint)
    self.rings = []           # (cx, cy, inner, outer, start, end, segments, color)
    self.order = []           # draw calls in order
    self.texture_id = 7
    self.image_size = (300, 200)

  def load_image(self, path):
    self.loaded_images.append(path)
    return types.SimpleNamespace(width=self.image_size[0], height=self.image_size[1])

  def image_resize(self, image, w, h):
    self.resizes.append((w, h))
    image.width, image.height = w, h

  def load_texture_from_image(self, image):
    tex = types.SimpleNamespace(id=self.texture_id, width=image.width, height=image.height)
    self.textures.append(tex)
    return tex

  def unload_image(self, image):
    self.unloaded_images += 1

  def draw_circle(self, cx, cy, radius, color):
    self.order.append('circle')
    self.circles.append((cx, cy, radius, color))

  def draw_ring(self, center, inner, outer, start, end, segments, color):
    self.order.append('ring')
    self.rings.append((center.x, center.y, inner, outer, start, end, segments, color))

  def draw_texture_ex(self, tex, pos, rotation, scale, tint):
    self.order.append('icon')
    self.textures_drawn.append((tex, pos.x, pos.y, tint))

  @staticmethod
  def Rectangle(x, y, width, height):
    return types.SimpleNamespace(x=x, y=y, width=width, height=height)

  @staticmethod
  def Vector2(x, y):
    return types.SimpleNamespace(x=x, y=y)

  @staticmethod
  def Color(r, g, b, a):
    return (r, g, b, a)


@pytest.fixture
def stage(emblem, monkeypatch, tmp_path):
  """The overlay drawing into a 1780x1020 content rect at (30, 30), with an icons dir holding bmw.png."""
  icons = tmp_path / 'logos' / 'icons'
  icons.mkdir(parents=True)
  (icons / 'bmw.png').write_bytes(b'png')
  clock = types.SimpleNamespace(t=1000.0)
  state = types.SimpleNamespace(rl=FakeRl(), ui_state=types.SimpleNamespace(CP=None), icons=icons, clock=clock)
  selfdrive = types.SimpleNamespace(personality='standard')
  state.received = {'selfdriveState'}
  car_state = types.SimpleNamespace(cruiseState=types.SimpleNamespace(enabled=True))
  state.ui_state.sm = {'selfdriveState': selfdrive, 'carState': car_state}
  state.ui_state.engaged = True
  state.ui_state.has_longitudinal_control = True
  state.ui_state.received_since_started = lambda service: service in state.received
  fake_config = types.ModuleType('config')
  fake_config.PLUGINS_REPO_DIR = str(tmp_path)
  ui_mod = types.ModuleType('openpilot.selfdrive.ui.ui_state')
  ui_mod.ui_state = state.ui_state
  ui_mod.UIStatus = types.SimpleNamespace(DISENGAGED='disengaged', OVERRIDE='override', ENGAGED='engaged')
  for name in ('openpilot', 'openpilot.selfdrive', 'openpilot.selfdrive.ui', 'openpilot.selfdrive.ui.onroad'):
    monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
  road_view = types.ModuleType('openpilot.selfdrive.ui.onroad.augmented_road_view')
  road_view.BORDER_COLORS = {'disengaged': 'border blue', 'override': 'border grey', 'engaged': 'border green'}
  alerts = types.ModuleType('openpilot.selfdrive.ui.onroad.alert_renderer')
  alerts.AlertStatus = types.SimpleNamespace(normal='normal', userPrompt='userPrompt', critical='critical')
  alerts.ALERT_COLORS = {'normal': 'alert black', 'userPrompt': 'alert orange', 'critical': 'alert red'}
  monkeypatch.setitem(sys.modules, road_view.__name__, road_view)
  monkeypatch.setitem(sys.modules, alerts.__name__, alerts)
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.ui_state', ui_mod)
  monkeypatch.setitem(sys.modules, 'config', fake_config)
  monkeypatch.syspath_prepend(_DIR)   # the registry puts the plugin's dir on sys.path
  monkeypatch.setitem(sys.modules, 'raylib_nb', state.rl)
  monkeypatch.setattr(emblem.time, 'monotonic', lambda: clock.t)
  state.content = FakeRl.Rectangle(30, 30, 1780, 1020)

  def set_car(brand, fingerprint=''):
    state.ui_state.CP = types.SimpleNamespace(brand=brand, carFingerprint=fingerprint)

  def set_personality(personality):
    selfdrive.personality = personality

  def set_mode(engaged, cruise):
    state.ui_state.engaged = engaged
    car_state.cruiseState.enabled = cruise

  state.set_car = set_car
  state.set_personality = set_personality
  state.set_mode = set_mode
  state.draw = lambda: emblem.on_render_overlay(None, state.content)
  return state


class TestGeometry:
  def test_old_experimental_button_spot(self, emblem):
    # 0.11.2 hud_renderer: x = rect.x + rect.width - border(30) - button(192), y = rect.y + border(30)
    assert emblem.button_rect(FakeRl.Rectangle(30, 30, 1780, 1020)) == (30 + 1780 - 30 - 192, 30 + 30, 192, 192)

  def test_follows_the_content_rect(self, emblem):
    assert emblem.button_rect(FakeRl.Rectangle(0, 0, 2000, 1000)) == (2000 - 30 - 192, 30, 192, 192)

  def test_icon_leaves_12px_to_the_circle_edge(self, emblem):
    assert emblem.ICON_MAX == 192 - 24


class TestDrawing:
  def test_circle_and_white_icon_at_the_button_centre(self, emblem, stage):
    stage.set_car('bmw')
    stage.draw()
    rl = stage.rl
    cx, cy = 30 + 1780 - 30 - 96, 30 + 30 + 96
    assert rl.circles == [(cx, cy, 96, (0, 0, 0, 77))]   # 30 % black
    ((tex, x, y, tint),) = rl.textures_drawn
    assert tint == (255, 255, 255, 255)
    assert (x, y) == (cx - tex.width // 2, cy - tex.height // 2)

  def test_icon_is_fitted_keeping_its_aspect(self, emblem, stage):
    stage.set_car('bmw')
    stage.draw()
    assert stage.rl.resizes == [(168, 112)]   # 300x200 into 168
    assert stage.rl.loaded_images == [str(stage.icons / 'bmw.png')]

  def test_a_make_with_its_own_icon_gets_it(self, emblem, stage):
    (stage.icons / 'chevrolet.png').write_bytes(b'png')
    stage.set_car('gm', 'CHEVROLET_BOLT_EUV')
    stage.draw()
    assert stage.rl.loaded_images == [str(stage.icons / 'chevrolet.png')]

  def test_returns_default_unchanged(self, emblem, stage):
    stage.set_car('bmw')
    assert emblem.on_render_overlay('keep', stage.content) == 'keep'


class TestPersonalityRing:
  CX, CY = 30 + 1780 - 30 - 96, 30 + 30 + 96
  YELLOW, GREEN, BLUE = 'alert orange', 'border green', 'border blue'   # the stock tables' own colours

  def emblem_only(self, rl):
    """The emblem is drawn exactly as it is without a ring."""
    assert rl.rings == []
    assert rl.order == ['circle', 'icon']
    assert rl.circles == [(self.CX, self.CY, 96, (0, 0, 0, 77))]
    assert [(x, y) for _, x, y, _ in rl.textures_drawn] == [(self.CX - 84, self.CY - 56)]

  @pytest.mark.parametrize('personality, color', [('aggressive', YELLOW), ('standard', GREEN), ('relaxed', BLUE)])
  def test_colour_and_geometry(self, emblem, stage, personality, color):
    stage.set_car('bmw')
    stage.set_personality(personality)
    stage.draw()
    assert stage.rl.rings == [(self.CX, self.CY, 84, 96, 0, 360, 36, color)]

  def test_circle_then_ring_then_icon_and_nothing_moves(self, emblem, stage):
    stage.set_car('bmw')
    stage.draw()
    rl = stage.rl
    assert rl.order == ['circle', 'ring', 'icon']
    assert rl.circles == [(self.CX, self.CY, 96, (0, 0, 0, 77))]
    assert [(x, y) for _, x, y, _ in rl.textures_drawn] == [(self.CX - 84, self.CY - 56)]

  def test_a_change_shows_on_the_next_frame(self, emblem, stage):
    stage.set_car('bmw')
    for personality in ('aggressive', 'standard', 'relaxed', 'aggressive'):
      stage.set_personality(personality)
      stage.draw()
    assert [ring[-1] for ring in stage.rl.rings] == [self.YELLOW, self.GREEN, self.BLUE, self.YELLOW]

  @pytest.mark.parametrize('engaged, cruise', [(True, False), (False, False), (False, True)])   # LKA mode, disengaged
  def test_none_while_openpilot_does_not_control_the_speed(self, emblem, stage, engaged, cruise):
    stage.set_car('bmw')
    stage.set_mode(engaged, cruise)
    stage.draw()
    self.emblem_only(stage.rl)

  def test_comes_and_goes_with_speed_control(self, emblem, stage):
    stage.set_car('bmw')
    counts = []
    for mode in ((True, True), (True, False), (True, True), (False, False)):
      stage.set_mode(*mode)
      stage.draw()
      counts.append(len(stage.rl.rings))
    assert counts == [1, 1, 2, 2]

  def test_none_until_received_this_drive(self, emblem, stage):
    stage.received.clear()   # the capnp default is aggressive: it would flash yellow
    stage.set_car('bmw')
    stage.set_personality('aggressive')
    stage.draw()
    self.emblem_only(stage.rl)

  def test_none_without_longitudinal_control(self, emblem, stage):
    stage.ui_state.has_longitudinal_control = False
    stage.set_car('bmw')
    stage.draw()
    self.emblem_only(stage.rl)

  @pytest.mark.parametrize('unknown', ['sporty', 7, None])
  def test_unknown_personality_is_no_ring(self, emblem, stage, unknown):
    stage.set_car('bmw')
    stage.set_personality(unknown)
    stage.draw()
    self.emblem_only(stage.rl)

  def test_failing_read_still_draws_the_emblem(self, emblem, stage):
    stage.ui_state.sm = {}
    stage.set_car('bmw')
    stage.draw()
    self.emblem_only(stage.rl)

  def test_failing_ring_still_draws_the_emblem(self, emblem, stage):
    def boom(*args):
      raise RuntimeError('no ring')
    stage.rl.draw_ring = boom
    stage.set_car('bmw')
    stage.draw()
    self.emblem_only(stage.rl)

  def test_no_emblem_no_ring(self, emblem, stage):
    stage.set_car('notabrand')
    stage.draw()
    assert stage.rl.order == []


class TestNothingToShow:
  def test_no_car_params_draws_nothing(self, emblem, stage):
    stage.draw()
    assert stage.rl.circles == [] and stage.rl.textures_drawn == []

  def test_brand_without_an_icon_draws_nothing(self, emblem, stage):
    stage.set_car('notabrand')
    stage.draw()
    assert stage.rl.circles == [] and stage.rl.textures_drawn == []
    assert stage.rl.loaded_images == []

  def test_empty_brand_draws_nothing(self, emblem, stage):
    stage.set_car('')
    stage.draw()
    assert stage.rl.circles == []

  def test_texture_that_fails_to_load_draws_nothing(self, emblem, stage):
    stage.rl.texture_id = 0
    stage.set_car('bmw')
    stage.draw()
    assert stage.rl.circles == [] and stage.rl.textures_drawn == []

  def test_a_broken_png_never_raises(self, emblem, stage):
    def boom(path):
      raise RuntimeError('bad png')
    stage.rl.load_image = boom
    stage.set_car('bmw')
    assert emblem.on_render_overlay('d', stage.content) == 'd'
    assert stage.rl.circles == []


class TestLoadedOnce:
  def test_texture_is_loaded_once_across_frames(self, emblem, stage):
    stage.set_car('bmw')
    for _ in range(5):
      stage.draw()
      stage.clock.t += 0.016
    assert len(stage.rl.loaded_images) == 1 and len(stage.rl.textures) == 1
    assert stage.rl.unloaded_images == 1
    assert len(stage.rl.circles) == 5
    assert all(t is stage.rl.textures[0] for t, *_ in stage.rl.textures_drawn)

  def test_unknown_brand_is_not_looked_up_every_frame(self, emblem, stage, monkeypatch):
    calls = []
    real = os.path.isfile
    monkeypatch.setattr(emblem.os.path, 'isfile', lambda p: calls.append(p) or real(p))
    stage.set_car('notabrand')
    for _ in range(5):
      stage.draw()
    assert len(calls) == 1


class TestCarParamsArriveLate:
  def test_picked_up_once_it_arrives(self, emblem, stage):
    stage.draw()                       # first frames: ui_state.CP is still None
    assert stage.rl.circles == []
    stage.set_car('bmw')
    stage.clock.t += emblem.VEHICLE_RETRY_S
    stage.draw()
    assert len(stage.rl.circles) == 1 and len(stage.rl.textures_drawn) == 1

  def test_retries_are_paced_not_per_frame(self, emblem, stage):
    reads = []

    class Counting:
      @property
      def CP(self):
        reads.append(1)
        return None

    sys.modules['openpilot.selfdrive.ui.ui_state'].ui_state = Counting()
    for _ in range(10):
      stage.draw()
      stage.clock.t += 0.016   # 160 ms: well inside one retry period
    assert len(reads) == 1

  def test_empty_brand_is_retried_too(self, emblem, stage):
    stage.set_car('')
    stage.draw()
    stage.set_car('bmw')
    stage.clock.t += emblem.VEHICLE_RETRY_S
    stage.draw()
    assert len(stage.rl.textures_drawn) == 1


class TestRegistration:
  def test_manifest_routes_the_overlay_hook_to_hooks_before_the_ssd_pill(self):
    # one callback per hook per plugin: hooks.on_render_overlay runs the emblem and the road info overlay
    with open(os.path.join(_DIR, 'plugin.json')) as f:
      entry = json.load(f)['hooks']['ui.render_overlay']
    assert (entry['module'], entry['function']) == ('hooks', 'on_render_overlay')
    assert entry.get('priority', 50) < 70   # c3_compat's SSD pill (priority 70) is drawn on top of the emblem

  def test_hook_draws_the_emblem_then_the_road_info(self, stage, monkeypatch):
    order = []
    spec = importlib.util.spec_from_file_location('ui_mod_hooks_under_test', os.path.join(_DIR, 'hooks.py'))
    hooks_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hooks_mod)
    for name in ('brand_emblem', 'road_info_overlay'):
      fake = types.ModuleType(name)
      fake.on_render_overlay = lambda default, rect, n=name: order.append(n)
      monkeypatch.setitem(sys.modules, name, fake)
    assert hooks_mod.on_render_overlay('keep', stage.content) == 'keep'
    assert order == ['brand_emblem', 'road_info_overlay']

  def test_a_failing_emblem_does_not_take_the_road_info_down(self, stage, monkeypatch):
    spec = importlib.util.spec_from_file_location('ui_mod_hooks_under_test2', os.path.join(_DIR, 'hooks.py'))
    hooks_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hooks_mod)
    ran = []
    bad = types.ModuleType('brand_emblem')
    bad.on_render_overlay = lambda d, r: (_ for _ in ()).throw(RuntimeError('x'))
    good = types.ModuleType('road_info_overlay')
    good.on_render_overlay = lambda d, r: ran.append(1)
    monkeypatch.setitem(sys.modules, 'brand_emblem', bad)
    monkeypatch.setitem(sys.modules, 'road_info_overlay', good)
    hooks_mod.on_render_overlay(None, stage.content)
    assert ran == [1]

  def test_there_is_a_white_icon_for_bmw(self):
    assert os.path.isfile(os.path.join(_REPO, 'logos', 'icons', 'bmw.png'))

  def test_stale_removed_button_note_is_gone(self):
    with open(os.path.join(_DIR, 'hooks.py')) as f:
      assert 'removed the experimental-mode button' not in f.read()
