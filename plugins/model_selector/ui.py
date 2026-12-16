"""Model selector UI — injected into Software panel via ui.software_settings_extend hook.

All UI imports are lazy (inside on_software_settings_extend) to avoid circular
imports when the hook is loaded during SoftwareLayout.__init__.
"""
import json
import math
import os
import subprocess
import shutil
import time
from pathlib import Path

from config import PLUGINS_RUNTIME_DIR
from model_swapper import ModelSwapper, ModelType, activation_allowed, read_drift, write_drift

try:
  from plugins.model_selector import catalog
except ImportError:
  import catalog

PLUGINS_DIR = PLUGINS_RUNTIME_DIR
PYTHON_BIN = '/usr/local/venv/bin/python'

_SWAPPERS = {
  'driving': ModelSwapper(ModelType.DRIVING),
  'dm': ModelSwapper(ModelType.DM),
}

MODEL_TYPE_LABELS = {
  'driving': 'Driving Model',
  'dm': 'Driver Monitoring',
}

# Result codes for ModelActionDialog
ACTION_NONE = -1
ACTION_DELETE = 0
ACTION_CANCEL = 1
ACTION_ACTIVATE = 2


def _strip_emoji(text):
  return ''.join(c for c in text if ord(c) < 0x10000 or c.isalnum()).strip()


def _read_active(model_type):
  swapper = _SWAPPERS[model_type]
  try:
    raw = swapper.active_model_file.read_text().strip()
    try:
      data = json.loads(raw)
      model_id = data.get('id', raw)
      name = _strip_emoji(data.get('name', model_id))
    except (json.JSONDecodeError, AttributeError):
      # Plain string (e.g. written by echo), not JSON
      model_id = raw
      name = model_id
    date = ''
    try:
      with open(swapper.models_dir / model_id / 'model_info.json') as f:
        info = json.load(f)
        name = _strip_emoji(info.get('name', name))
        date = info.get('date', '')
    except Exception:
      pass
    label = swapper.catalog_label(model_id)
    name = _strip_emoji(label.get('name', name))
    date = label.get('date', date)
    display = f"{name} ({date})" if date else name
    return model_id, display
  except Exception:
    return '', 'unknown'


def _list_models(model_type):
  models = _SWAPPERS[model_type].list_models()
  return [{'id': m['id'], 'name': m.get('name', m['id']), 'date': m.get('date', ''),
           'verified': m.get('verified', False)}
          for m in models if m.get('has_onnx')]


def _display_label(model):
  label = f"{model['name']} ({model['date']})" if model['date'] else model['name']
  if not model.get('verified', True):
    label += '  — untested'
  return label


def _swap_model(model_type, model_id):
  _SWAPPERS[model_type].swap_model(model_id)


def _delete_model(model_type, model_id):
  model_dir = _SWAPPERS[model_type].models_dir / model_id
  if model_dir.is_dir():
    shutil.rmtree(model_dir)


def _find_script(name):
  d = Path(PLUGINS_DIR) / 'model_selector'
  s = d / name
  return s if s.exists() else None


def on_software_settings_extend(default, layout):
  """Hook: ui.software_settings_extend — inject model selector into Software panel."""
  from openpilot.common.swaglog import cloudlog
  cloudlog.info("model_selector: on_software_settings_extend called")
  # Lazy imports to avoid circular imports during SoftwareLayout.__init__
  import raylib_nb as rl
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app, FontWeight
  from openpilot.system.ui.widgets import Widget, DialogResult
  from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
  from openpilot.system.ui.widgets.list_view import button_item
  from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog
  from openpilot.system.ui.widgets.button import Button, ButtonStyle
  from openpilot.system.ui.widgets.label import Label

  class ModelActionDialog(Widget):
    """3-button dialog: [Delete] (red) | [Cancel] | [Activate] (blue)."""

    def __init__(self, model_name, can_activate=True, callback=None):
      super().__init__()
      self._callback = callback
      self._label = Label(model_name, 70, FontWeight.BOLD, text_color=rl.Color(201, 201, 201, 255))
      self._delete_btn = Button('Delete', lambda: self._done(ACTION_DELETE), button_style=ButtonStyle.DANGER)
      self._cancel_btn = Button('Cancel', lambda: self._done(ACTION_CANCEL))
      self._activate_btn = Button('Activate', lambda: self._done(ACTION_ACTIVATE), button_style=ButtonStyle.PRIMARY)
      self._activate_btn.set_enabled(can_activate)

    def _done(self, result):
      gui_app.pop_widget()
      if self._callback:
        self._callback(result)

    def _render(self, rect):
      margin = 200
      dialog_rect = rl.Rectangle(margin, margin, gui_app.width - 2 * margin, gui_app.height - 2 * margin)
      rl.draw_rectangle_rec(dialog_rect, rl.Color(27, 27, 27, 255))

      inner_margin = 50
      content = rl.Rectangle(dialog_rect.x + inner_margin, dialog_rect.y + inner_margin,
                             dialog_rect.width - 2 * inner_margin, dialog_rect.height - 2 * inner_margin)

      self._label.render(rl.Rectangle(content.x, content.y, content.width, 80))

      btn_h = 160
      btn_spacing = 30
      btn_y = content.y + content.height - btn_h
      btn_w = (content.width - 2 * btn_spacing) / 3

      self._delete_btn.render(rl.Rectangle(content.x, btn_y, btn_w, btn_h))
      self._cancel_btn.render(rl.Rectangle(content.x + btn_w + btn_spacing, btn_y, btn_w, btn_h))
      self._activate_btn.render(rl.Rectangle(content.x + 2 * (btn_w + btn_spacing), btn_y, btn_w, btn_h))

  class ModelSelectorUI:
    """Manages model selector widgets and background processes."""

    def __init__(self):
      self._model_btns = {}
      self._model_cache = {}
      self._check_proc = None
      self._untested_active = {}

      self.items = []
      for model_type, label in MODEL_TYPE_LABELS.items():
        btn = button_item(label, 'SELECT', callback=lambda mt=model_type: self._on_model_select(mt))
        btn.action_item.set_value('...')
        self._model_btns[model_type] = btn
        self.items.append(btn)

      self._last_check_time = None

      self._new_models_btn = button_item('Tested Models', 'CHECK', callback=self._on_check_new_models)
      self._new_models_btn.action_item.set_value('up to date, last checked never')
      _orig_hint = self._new_models_btn.action_item.get_width_hint
      self._new_models_btn.action_item.get_width_hint = lambda _o=_orig_hint: math.ceil(_o())
      self.items.append(self._new_models_btn)

    def _time_ago(self):
      if self._last_check_time is None:
        return 'never'
      diff = int(time.monotonic() - self._last_check_time)
      if diff < 60:
        return 'now'
      if diff < 3600:
        m = diff // 60
        return f'{m} minute{"s" if m != 1 else ""} ago'
      if diff < 86400:
        h = diff // 3600
        return f'{h} hour{"s" if h != 1 else ""} ago'
      d = diff // 86400
      return f'{d} day{"s" if d != 1 else ""} ago'

    def show(self):
      self._untested_active = {}
      # Published by on_health_check in plugind; the UI never hashes.
      drift = read_drift()
      for model_type in MODEL_TYPE_LABELS:
        # One bad model type (e.g. a garbled catalog) must not take the whole
        # panel down — degrade that row instead of raising out of show().
        try:
          _SWAPPERS[model_type].import_stock()
          models = _list_models(model_type)
          self._model_cache[model_type] = models
          active_id, active_name = _read_active(model_type)
          if active_id and not catalog.is_verified(model_type, active_id):
            self._untested_active[model_type] = active_id
            active_name = f'{active_name} — untested'
            if not any(m.get('verified') for m in models):
              # The recovery offer (SELECT -> "switch to baseline") only
              # fires when the baseline is actually installed locally; if it
              # isn't (and nothing else verified is either) that offer never
              # appears and every row in the list is greyed out with no
              # explanation. Say so here instead of leaving a dead end.
              active_name = f'{active_name}, none tested for this openpilot version'
          if drift.get(model_type) is True:
            active_name += ' — active file differs, re-activate'
          self._model_btns[model_type].action_item.set_value(active_name)
        except Exception:
          pass
      self._set_status(f'up to date, last checked {self._time_ago()}')

    def update(self):
      if self._check_proc is not None and self._check_proc.poll() is not None:
        self._on_check_complete()

    def _set_status(self, status):
      self._new_models_btn.action_item.set_value(status)

    def _on_model_select(self, model_type):
      models = self._model_cache.get(model_type, [])
      if not models:
        return

      # Untested active model (the normal consequence of a catpilot update):
      # offer the release default once, then fall through to the normal list.
      baseline = catalog.baseline_entry(model_type)
      if model_type in self._untested_active and baseline:
        if baseline['id'] in {m['id'] for m in models}:
          def on_recover(r, mt=model_type, bid=baseline['id']):
            if r == DialogResult.CONFIRM:
              self._activate(mt, bid)
            else:
              # Declining clears the flag so the offer does not repeat, then
              # opens the list the user originally asked for.
              self._untested_active.pop(mt, None)
              self._on_model_select(mt)

          gui_app.push_widget(ConfirmDialog(
            f"The active model is not tested with openpilot {catalog.openpilot_version()}. "
            f"Switch to {baseline.get('name', baseline['id'])}?",
            'Switch', cancel_text='Keep', callback=on_recover))
          return

      active_id = _read_active(model_type)[0]
      # A drifted active model stays activatable: re-activating it puts its
      # file back (published by on_health_check; the UI never hashes).
      drifted = read_drift().get(model_type) is True
      options = [_display_label(m) for m in models]
      current = ''
      for i, m in enumerate(models):
        if m['id'] == active_id:
          current = options[i]
          break

      dlg = MultiOptionDialog(MODEL_TYPE_LABELS[model_type], options, current=current)
      # callback wired below after on_select is defined (on_select references dlg.selection)

      def on_select(result):
        if result != DialogResult.CONFIRM:
          return
        for i, m in enumerate(models):
          if options[i] == dlg.selection:
            is_active = m['id'] == active_id

            def on_action(r, mt=model_type, mid=m['id'], prev=active_id):
              if r == ACTION_DELETE:
                if mid == prev:
                  gui_app.push_widget(ConfirmDialog('Cannot delete the active model.', 'OK', cancel_text='',
                                                    callback=lambda _: None))
                  return
                _delete_model(mt, mid)
                self._model_cache[mt] = _list_models(mt)
              elif r == ACTION_ACTIVATE:
                if not m.get('verified', False):
                  gui_app.push_widget(ConfirmDialog(
                    f'This model has not been tested with openpilot {catalog.openpilot_version()}.',
                    'OK', cancel_text='', callback=lambda _: None))
                  return
                self._activate(mt, mid)

            action_dlg = ModelActionDialog(_display_label(m),
                                           can_activate=activation_allowed(m, is_active, drifted),
                                           callback=on_action)
            gui_app.push_widget(action_dlg)
            return

      dlg._callback = on_select
      gui_app.push_widget(dlg)

    def _activate(self, model_type, model_id):
      """Swap to model_id and prompt for the reboot that makes it take effect."""
      prev = _read_active(model_type)[0]
      try:
        _swap_model(model_type, model_id)
      except Exception:
        gui_app.push_widget(ConfirmDialog('Model swap failed.', 'OK', cancel_text='',
                                          callback=lambda _: None))
        return

      _, new_name = _read_active(model_type)
      if model_type in self._model_btns:
        self._model_btns[model_type].action_item.set_value(new_name)

      def on_reboot(r2, mt2=model_type, prev2=prev):
        if r2 == DialogResult.CONFIRM:
          ui_state.params.put_bool_nonblocking("DoReboot", True)
          return
        # Canceling reverts, so a canceled activation is a no-op. Reverting to an
        # untested previous model is refused by the gate; the new model then
        # simply stays, which is the safer of the two outcomes.
        try:
          _swap_model(mt2, prev2)
          _, reverted_name = _read_active(mt2)
          if mt2 in self._model_btns:
            self._model_btns[mt2].action_item.set_value(reverted_name)
        except Exception:
          pass

      gui_app.push_widget(ConfirmDialog('Model swapped. Reboot to activate.', 'Reboot',
                                        cancel_text='Cancel', callback=on_reboot))

    def _on_check_new_models(self):
      script = _find_script('model_download.py')
      if not script:
        return

      if self._check_proc is not None and self._check_proc.poll() is None:
        return

      self._set_status('checking...')
      self._new_models_btn.action_item.set_enabled(False)

      self._check_proc = subprocess.Popen(
        [PYTHON_BIN, str(script), 'check-updates'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
      )

    def _on_check_complete(self):
      proc = self._check_proc
      self._check_proc = None
      self._new_models_btn.action_item.set_enabled(True)

      if proc.returncode != 0:
        self._set_status('check failed')
        return

      try:
        updates = json.loads(proc.stdout.read().decode())
      except Exception:
        self._set_status('check failed')
        return

      total = updates.get('total', 0)
      self._last_check_time = time.monotonic()
      if total == 0:
        if updates.get('verified_total', 0) == 0:
          self._set_status(f"no tested models for {updates.get('version') or 'this version'}")
        else:
          self._set_status('up to date, last checked now')
        return

      TYPE_PREFIX = {'driving': 'Driving', 'dm': 'DM'}
      new_models = []
      for key in ('driving', 'dm'):
        for m in updates.get(key, []):
          name = m.get('name', m.get('id', ''))
          new_models.append({'id': m['id'], 'type': key, 'name': name, 'date': m.get('date', ''),
                             'prefix': TYPE_PREFIX[key]})
      new_models.sort(key=lambda m: m.get('date', ''), reverse=True)

      self._set_status(f'{total} available')

      options = [f"{m['prefix']}: {_display_label(m)}" for m in new_models]

      def on_result(result):
        if result != DialogResult.CONFIRM:
          return
        for i, m in enumerate(new_models):
          if options[i] == dlg.selection:
            self._start_download(m['type'], m['id'])
            return

      dlg = MultiOptionDialog('Tested Models', options, current='', callback=on_result)
      gui_app.push_widget(dlg)

    def _start_download(self, model_type, model_id):
      script = _find_script('model_download.py')
      if not script:
        return

      self._set_status('downloading')
      self._new_models_btn.action_item.set_enabled(False)

      self._check_proc = subprocess.Popen(
        [PYTHON_BIN, str(script), 'download', model_id, '--type', model_type],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
      )

      self._download_model_type = model_type
      _orig_complete = self._on_check_complete

      def on_download_complete():
        proc = self._check_proc
        self._check_proc = None
        self._on_check_complete = _orig_complete
        self._new_models_btn.action_item.set_enabled(True)

        if proc.returncode != 0:
          self._set_status('download failed')
          return

        self._model_cache[self._download_model_type] = _list_models(self._download_model_type)
        self._set_status('download complete')

      self._on_check_complete = on_download_complete

  manager = ModelSelectorUI()
  layout._plugin_items.extend(manager.items)
  layout._plugin_updaters.append(manager.update)
  layout._plugin_show_cbs.append(manager.show)


def on_health_check(acc, **kwargs):
  # Proactively cache compiled pkl files for the active models.
  # device.health_check runs every 5s; cache_compiled_pkl is idempotent
  # (only copies files not already in cache), so repeated calls are safe.
  # This ensures pkl files are saved to /data/models/ as soon as tinygrad
  # compiles them, so switching back to a model skips recompilation.
  for model_type in ('driving', 'dm'):
    try:
      _SWAPPERS[model_type].import_stock()
    except Exception:
      pass

  drift = {}
  for model_type_key, swapper in _SWAPPERS.items():
    drift[model_type_key] = False
    try:
      active_id = swapper.get_active_model()
    except Exception:
      continue
    if not active_id or active_id == 'unknown':
      continue
    # Own try: a failing drift check must not skip the pkl caching below
    # (cache_compiled_pkl applies its own drift gate).
    try:
      drift[model_type_key] = swapper.active_file_matches(active_id) is False
    except Exception:
      pass
    try:
      count = swapper.cache_compiled_pkl(active_id)
      if count > 0:
        from openpilot.common.swaglog import cloudlog
        cloudlog.info(f"model_selector: cached {count} pkl files for {model_type_key}/{active_id}")
    except Exception:
      pass
  try:
    write_drift(drift)
  except Exception:
    pass
  return {**acc, "model_selector": {"status": "ok"}}
