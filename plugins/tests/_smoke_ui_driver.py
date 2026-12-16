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
rows = step('ui.vehicle_settings', lambda: hooks.run('ui.vehicle_settings', [], CP)) or []
titles = [getattr(i, 'title', None) or getattr(i, '_title', '') for i in rows]
print('RESULT ' + json.dumps({'discovered': discovered, 'loaded': loaded, 'errors': errors, 'ran': ran,
                              'problems': problems, 'vehicle_rows': titles, 'right_column_ok': column_ok, 'right_texts': len(seen['texts']),
                              'hooks': hooks.get_registered_hooks()}, default=str))
