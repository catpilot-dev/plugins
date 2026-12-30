"""Driver for test_load_smoke_v1_0.py: runs in a subprocess with the catpilot v1.0 tree importable.

Loads every plugin through the real PluginRegistry, then drives the UI hooks the way the UI does
(settings panels, home widgets, a rendered frame on raylib_nb's headless backend, overlays, the
screen-capture hooks, vehicle settings) and prints one JSON line with what failed.
usage: _smoke_ui_driver.py <plugins dir> <scratch dir>
"""
import json
import os
import sys
import traceback
import types

plugins_dir, scratch = sys.argv[1], sys.argv[2]
os.environ['RAYLIB_BACKEND'] = 'headless'
for var, sub in (('PLUGINS_RUNTIME_DIR', 'runtime'), ('PLUGINS_REPO_DIR', 'repo'), ('MEDIA_DIR', 'media'), ('PARAMS_DIR', 'params')):
  os.environ[var] = os.path.join(scratch, sub)
  os.makedirs(os.environ[var], exist_ok=True)

problems, ran = [], []


def step(name, fn):
  try:
    r = fn()
    ran.append(name)
    return r
  except Exception:
    problems.append({'step': name, 'error': traceback.format_exc()[-1500:]})


import raylib_nb as rl  # noqa: E402
from openpilot.system.ui.lib.application import gui_app  # noqa: E402
from openpilot.selfdrive.plugins import manifest as M, registry as R  # noqa: E402
from openpilot.selfdrive.plugins.hooks import hooks  # noqa: E402

gui_app.init_window('smoke', 20)
_orig = M.check_compatibility
# device_filter is a separate gate and this is a PC; the openpilot version window is what is tested
R.check_compatibility = lambda m: _orig({k: v for k, v in m.items() if k != 'device_filter'})
reg = R.PluginRegistry(plugins_dir)
discovered = sorted(reg.discover())
hooks._loaded = True
loaded = {pid: reg.load_plugin(pid) for pid in discovered}
errors = {pid: reg.plugins[pid].error for pid in discovered if not loaded[pid]}
# pluginBusLog is injected into SERVICE_LIST by install.sh on a device; a bare checkout has no such service
hooks.unregister('ui.state_subscriptions', 'ui_mod')


class Settings:
  def __init__(self):
    self.panels = {}

  def add_panel(self, title, widget):
    self.panels[title] = widget
    return title


class Home:
  left = right = None

  def set_left_widget(self, w):
    self.left = w

  def set_right_widget(self, w):
    self.right = w

  def set_eco_update_checker(self, f):
    self.eco = f


class Software:
  _plugin_items, _plugin_updaters, _plugin_show_cbs = [], [], []


settings, home, soft = Settings(), Home(), Software()
step('ui.settings_extend', lambda: hooks.run('ui.settings_extend', None, settings))
step('ui.home_extend', lambda: hooks.run('ui.home_extend', None, home))
step('ui.software_settings_extend', lambda: hooks.run('ui.software_settings_extend', None, soft))
if not soft._plugin_items:
  problems.append({'step': 'model_selector items', 'error': 'no items added to the Software panel'})


def render(widget, rect):
  rl.begin_drawing()
  rl.clear_background(rl.BLACK)
  widget.show_event()
  widget.render(rect)
  rl.end_drawing()


for title, w in settings.panels.items():
  step('render panel ' + title, lambda w=w: render(w, rl.Rectangle(0, 0, 1000, 800)))
def titles_of(items):
  return [getattr(i, 'title', None) or getattr(i, '_title', '') for i in items]


driving_rows = titles_of(getattr(getattr(settings.panels.get('Driving'), '_scroller', None), '_items', []))

# The right widget owns the whole home right column since 1.0 (the 125 px exp-button strip above it
# is gone): it must paint its background over exactly the rect it is given and keep its rows inside it.
col = rl.Rectangle(40, 20, 750, 1000)
seen = {'rects': [], 'texts': []}
_orig_rr, _orig_dt = rl.draw_rectangle_rounded, rl.draw_text_ex
rl.draw_rectangle_rounded = lambda r, *a: (seen['rects'].append((r.x, r.y, r.width, r.height)), _orig_rr(r, *a))[1]
rl.draw_text_ex = lambda f, t, pos, *a: (seen['texts'].append((pos.x, pos.y)), _orig_dt(f, t, pos, *a))[1]
if home.right is not None:
  step('render home right column', lambda: render(home.right, col))
rl.draw_rectangle_rounded, rl.draw_text_ex = _orig_rr, _orig_dt
column_ok = bool(seen['rects']) and seen['rects'][0] == (40, 20, 750, 1000) and all(
  40 <= x <= 40 + 750 and 20 <= y <= 20 + 1000 for x, y in seen['texts'])

# The brand emblem in the home right column (a plain, non-interactive logo). openpilot 1.0 builds the home
# layout before ui_state has CarParams, so the widget must pick the car up later. Real emblem assets are
# copied into the scratch PLUGINS_REPO_DIR (drive_stats reads <repo>/logos/emblems/<brand>.png).
import shutil  # noqa: E402
emb_dir = os.path.join(os.environ['PLUGINS_REPO_DIR'], 'logos', 'emblems')
os.makedirs(emb_dir, exist_ok=True)
shutil.copy(os.path.join(os.path.dirname(plugins_dir), 'logos', 'emblems', 'bmw.png'), emb_dir)
from opendbc.car.structs import car as _car  # noqa: E402
from openpilot.selfdrive.ui.ui_state import ui_state  # noqa: E402

emblem = {}


def draw_and_record(widget, rect):
  """Render once; return the draw_texture_pro dest rects drawn."""
  dests = []
  orig = rl.draw_texture_pro
  rl.draw_texture_pro = lambda t, src, dst, *a: (dests.append((t.id, dst.x, dst.y, dst.width, dst.height)), orig(t, src, dst, *a))[1]
  try:
    render(widget, rect)
  finally:
    rl.draw_texture_pro = orig
  return dests


def emblem_scenarios():
  w = home.right
  ui_state.CP = None
  w._vehicle_tried_t = 0.0
  emblem['unknown_car_yet'] = [d for d in draw_and_record(w, col)]                # no CarParams: nothing
  emblem['no_texture_yet'] = w._brand_texture is None
  ui_state.CP = _car.CarParams.new_message(brand='bmw', carFingerprint='BMW_E90')
  w._vehicle_tried_t = 0.0                                                         # the retry interval has passed
  emblem['bmw'] = draw_and_record(w, col)
  emblem['bmw_tex_id'] = w._brand_texture.id if w._brand_texture is not None else 0
  emblem['bmw_size'] = (w._brand_texture.width, w._brand_texture.height) if w._brand_texture is not None else None
  from drive_stats import DriveStatsWidget
  ui_state.CP = _car.CarParams.new_message(brand='notabrand', carFingerprint='NOT A CAR')
  other = DriveStatsWidget()
  emblem['other_texture'] = other._brand_texture is None
  emblem['other_fingerprint'] = other._fingerprint
  emblem['other'] = draw_and_record(other, col)
  ui_state.CP = None


step('emblem scenarios', emblem_scenarios)
emblem['col'] = (40, 20, 750, 1000)

for name, w in (('home left', home.left), ('home right', home.right)):
  if w is None:
    problems.append({'step': name, 'error': 'widget not set'})
  else:
    step('render ' + name, lambda w=w: render(w, rl.Rectangle(0, 0, 1000, 1000)))


def overlays():
  rl.begin_drawing()
  rl.clear_background(rl.BLACK)
  hooks.run('ui.render_overlay', None, rl.Rectangle(30, 30, 1780, 1020))
  hooks.run('ui.pre_end_drawing', None)
  rl.end_drawing()
  hooks.run('ui.post_end_drawing', None)


step('overlays + screen capture hooks', overlays)

from opendbc.car.structs import car  # noqa: E402
CP = car.CarParams.new_message(brand='bmw')


def personality_rings():
  """The onroad emblem on real raylib, with real selfdriveState messages received by the real ui_state."""
  from openpilot.cereal import log, messaging
  icons = os.path.join(os.environ['PLUGINS_REPO_DIR'], 'logos', 'icons')
  os.makedirs(icons, exist_ok=True)
  shutil.copy(os.path.join(os.path.dirname(plugins_dir), 'logos', 'icons', 'bmw.png'), icons)
  import brand_emblem
  brand_emblem._tried_t = None   # the overlay step above has just looked for a car
  ui_state.CP = CP
  ui_state.has_longitudinal_control = True
  colors, orig = [], rl.draw_ring
  rl.draw_ring = lambda c, inner, outer, a0, a1, n, col: (colors.append((col.r, col.g, col.b)), orig(c, inner, outer, a0, a1, n, col))[1]

  def frame():
    colors.clear()
    rl.begin_drawing()
    rl.clear_background(rl.BLACK)
    height, width = gui_app.screen_frame().shape[:2]   # a PC gets the small screen: 536x240
    brand_emblem.on_render_overlay(None, rl.Rectangle(0, 0, width, height))
    rl.end_drawing()
    cx, cy = width - 30 - 96, 30 + 96
    pixel = gui_app.screen_frame()[::-1][cy, cx - 90][:3].tolist()   # middle of the ring's band
    return {'drawn': list(colors), 'pixel': pixel}

  out = {'not_received': frame(), 'emblem_loaded': brand_emblem._texture is not None}
  ui_state.sm.update_msgs(0.0, [])   # received_since_started counts from the frame after the start

  def receive(personality, enabled=True, cruise=True):
    sd, cs = messaging.new_message('selfdriveState'), messaging.new_message('carState')
    sd.selfdriveState.personality, sd.selfdriveState.enabled = personality, enabled
    cs.carState.cruiseState.enabled = cruise
    ui_state.sm.update_msgs(0.0, [sd.as_reader(), cs.as_reader()])

  started, ui_state.started = ui_state.started, True   # engaged needs it
  for name in log.LongitudinalPersonality.schema.enumerants:
    receive(name)
    out[name] = frame()
  receive('standard', cruise=False)
  out['lka_mode'] = frame()
  receive('standard', enabled=False)
  out['disengaged'] = frame()
  ui_state.started = started
  rl.draw_ring = orig
  ui_state.CP = None
  return out


rings = step('personality rings', personality_rings)
rows = step('ui.vehicle_settings', lambda: hooks.run('ui.vehicle_settings', [], CP)) or []
print('RESULT ' + json.dumps({'discovered': discovered, 'loaded': loaded, 'errors': errors, 'ran': ran,
                              'problems': problems, 'emblem': emblem, 'vehicle_rows': titles_of(rows), 'driving_rows': driving_rows, 'rings': rings, 'right_column_ok': column_ok, 'right_texts': len(seen['texts']),
                              'hooks': hooks.get_registered_hooks()}, default=str))
