"""Last-drive fuel record for the Home screen.

DriveFuelTracker runs in the UI process (called from ui_overlay.on_ui_state_tick). It follows the
onroad edge, keeps the fuel burned since the drive began (from the card's `bmw_fuel` drive_l) and
on the offroad edge appends it to PLUGINS_RUNTIME_DIR/.last_drive_fuel.json:

    {'version': 1, 'drives': [{'start_time': float, 'fuel_l': float}, ...]}   newest last, <= MAX_DRIVES

ui_mod's Last Drive row reads the file (brand-agnostic, no import of this module) and shows the
average L/100km when an entry's start_time is within 2 s of the drive's. Several drives are kept so
a short ignition cycle that ui_mod's DriveTracker skips cannot remove the entry of the drive Home
still shows.

Not a hook module: ui_overlay imports it lazily.
"""
import json
import os

from config import PLUGINS_RUNTIME_DIR

LAST_DRIVE_FUEL_FILE = os.path.join(PLUGINS_RUNTIME_DIR, '.last_drive_fuel.json')
MAX_DRIVES = 20


def read_last_drive_fuel(path=None):
  """The file's dict ({'version': 1, 'drives': [...]}), or None when missing, corrupt or another version."""
  try:
    with open(path or LAST_DRIVE_FUEL_FILE) as f:
      data = json.load(f)
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('drives'), list):
    return None
  return data


class DriveFuelTracker:
  def __init__(self, path=None):
    self._path = path
    self._active = False
    self._start_time = 0.0
    self._baseline = None   # drive_l of the first payload after the edge (or after a card restart)
    self._last = None       # newest drive_l

  def tick(self, started: bool, payload: dict | None, now: float) -> None:
    if started:
      if not self._active:
        self._active = True
        self._start_time = now
        self._baseline = self._last = None
      if payload is not None:
        drive_l = float(payload['drive_l'])
        # A drive_l below the baseline: the card restarted (or a cached payload of the previous run
        # was read first). Re-baseline so the fuel never goes negative.
        if self._baseline is None or drive_l < self._baseline:
          self._baseline = drive_l
        self._last = drive_l
    elif self._active:
      self._active = False
      if self._baseline is not None and self._last is not None:
        self._append({'start_time': self._start_time, 'fuel_l': round(max(0.0, self._last - self._baseline), 6)})
      self._baseline = self._last = None

  def _append(self, entry: dict) -> None:
    path = self._path or LAST_DRIVE_FUEL_FILE
    data = read_last_drive_fuel(path)
    drives = data['drives'] if data else []   # missing / corrupt file: a fresh list
    drives = [d for d in drives if isinstance(d, dict)]
    drives.append(entry)
    out = {'version': 1, 'drives': drives[-MAX_DRIVES:]}
    try:
      tmp = path + '.tmp'
      with open(tmp, 'w') as f:
        json.dump(out, f)
      os.replace(tmp, path)
    except OSError:
      pass
