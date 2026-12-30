"""Drive statistics widget — vehicle info + stats from COD + last drive summary."""

import json
import os
import threading
import time
import urllib.request
from brand_logo import logo_name
from config import PLUGINS_REPO_DIR, PLUGINS_RUNTIME_DIR

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget

COD_BASE = "http://localhost"
EMBLEMS_DIR = os.path.join(PLUGINS_REPO_DIR, 'logos', 'emblems')
EMBLEM_SIZE = 260
HEADER_GAP = 56  # px between the model name and the first stats row
MIN_COL_GAP = 20  # px between neighbouring columns of a stats row
VEHICLE_RETRY_S = 1.0   # CarParams arrive after the home screen is built: ask again until they have

BG_COLOR = rl.Color(51, 51, 51, 255)
LABEL_COLOR = rl.Color(128, 128, 128, 255)
VALUE_COLOR = rl.WHITE

# Fuel of the last drives, written by a car plugin (e.g. bmw_e9x_e8x/fuel_drive.py); read here without
# importing it: {'version': 1, 'drives': [{'start_time': float, 'fuel_l': float}, ...]}, newest last.
LAST_DRIVE_FUEL_FILE = os.path.join(PLUGINS_RUNTIME_DIR, '.last_drive_fuel.json')
FUEL_MATCH_S = 2.0          # an entry belongs to the drive when the start stamps differ by less
MIN_FUEL_DISTANCE_M = 1000.0  # below 1 km an average is meaningless


def read_fuel_file(path=None):
  """The fuel file's dict, or None when missing, corrupt or not the expected shape."""
  try:
    with open(path or LAST_DRIVE_FUEL_FILE) as f:
      data = json.load(f)
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('drives'), list):
    return None
  return data


def hours_text(minutes):
  """Driving time in hours, with one decimal below 10 h."""
  hours = minutes / 60
  return f"{hours:.1f}" if 0 < hours and round(hours, 1) < 10 else f"{hours:.0f}"


def column_centers(x, w, widths):
  """Centre of each column: equal columns, or equal gaps when neighbours would come closer than MIN_COL_GAP."""
  col_w = w / len(widths)
  if all((a + b) / 2 + MIN_COL_GAP <= col_w for a, b in zip(widths, widths[1:])):
    return [x + (i + 0.5) * col_w for i in range(len(widths))]
  gap = (w - sum(widths)) / len(widths)
  centers, left = [], x + gap / 2
  for width in widths:
    centers.append(left + width / 2)
    left += width + gap
  return centers


def fuel_cell(drive, fuel):
  """(value, unit) of the Last Drive row's fuel cell, or None. `fuel` is the whole file dict; the entry
  nearest the drive's start_time within FUEL_MATCH_S is used, the drive must span >= 1 km."""
  try:
    if not drive or not fuel:
      return None
    distance_m = float(drive.get('distance_m') or 0)
    if distance_m < MIN_FUEL_DISTANCE_M:
      return None
    start = float(drive['start_time'])
    best = None
    for entry in fuel.get('drives', []):
      try:
        gap = abs(float(entry['start_time']) - start)
        fuel_l = float(entry['fuel_l'])
      except (KeyError, TypeError, ValueError):
        continue
      if gap < FUEL_MATCH_S and fuel_l >= 0 and (best is None or gap < best[0]):
        best = (gap, fuel_l)
    if best is None:
      return None
    return (f"{best[1] / (distance_m / 1000) * 100:.1f}", tr("L/100km"))
  except (KeyError, TypeError, ValueError, AttributeError):
    return None


class DriveStatsWidget(Widget):
  def __init__(self):
    super().__init__()
    dongle_id = Params().get("DongleId")
    self._dongle_id = (dongle_id if isinstance(dongle_id, str) else dongle_id.decode("utf-8")) if dongle_id else ""
    self._is_metric = Params().get_bool("IsMetric")
    self._stats = None
    self._fetching = False
    self._last_drive = None
    self._last_drive_mtime = None  # sentinel: force first check
    self._fuel = None
    self._fuel_mtime = None
    self.map_renderer = None  # public: shared with RouteMapWidget
    self._brand_texture = None
    self._fingerprint = ''
    self._vehicle_tried_t = 0.0
    self._load_vehicle_info()
    self.refresh()  # initial fetch on construction

  def _load_vehicle_info(self):
    """Fingerprint + brand emblem from the car's CarParams (a plain, non-interactive logo).

    The home layout is built before openpilot 1.0's UI params thread has read CarParamsPersistent,
    so ui_state.CP is usually still None here: _maybe_load_vehicle retries from the render loop
    until it is there. Which emblem: brand_logo.logo_name; nothing is drawn when there is none.
    """
    self._vehicle_tried_t = time.monotonic()
    try:
      from openpilot.selfdrive.ui.ui_state import ui_state
      CP = ui_state.CP
      if CP is not None:
        self._fingerprint = CP.carFingerprint
        if self._brand_texture is None:
          logo = logo_name(CP, EMBLEMS_DIR)
          if logo is not None:
            emblem_path = os.path.join(EMBLEMS_DIR, f'{logo}.png')
            image = rl.load_image(emblem_path)
            rl.image_resize(image, EMBLEM_SIZE, EMBLEM_SIZE)
            texture = rl.load_texture_from_image(image)
            rl.unload_image(image)
            if texture.id != 0:
              self._brand_texture = texture
    except Exception:
      pass

  def _maybe_load_vehicle(self):
    if not self._fingerprint and time.monotonic() - self._vehicle_tried_t >= VEHICLE_RETRY_S:
      self._load_vehicle_info()

  def show_event(self):
    super().show_event()
    self.refresh()

  def refresh(self):
    self._is_metric = Params().get_bool("IsMetric")
    self._maybe_reload()
    # Retry stats fetch if it hasn't succeeded yet (e.g. COD not ready at startup)
    if self._stats is None and not self._fetching:
      self._fetch_stats()

  def _maybe_reload(self):
    """Reload last drive and stats only when the data file changes (offroad transition)."""
    self._maybe_reload_fuel()
    from drive_tracker import LAST_DRIVE_FILE
    try:
      mtime = os.path.getmtime(LAST_DRIVE_FILE)
    except OSError:
      mtime = 0.0

    if mtime == self._last_drive_mtime:
      return

    self._last_drive_mtime = mtime
    try:
      from drive_tracker import get_last_drive
      drive = get_last_drive()
      if drive:
        self._last_drive = drive
        self._load_map_trace(drive)
      else:
        self._last_drive = None
        self._cleanup_map()
    except Exception:
      self._last_drive = None
      self._cleanup_map()

    # Stats also change after a drive — fetch from COD
    self._fetch_stats()

  def _maybe_reload_fuel(self):
    """Re-read the last-drive fuel file when its mtime changes (same pattern as .last_drive.json)."""
    try:
      mtime = os.path.getmtime(LAST_DRIVE_FUEL_FILE)
    except OSError:
      mtime = 0.0
    if mtime == self._fuel_mtime:
      return
    self._fuel_mtime = mtime
    self._fuel = read_fuel_file()

  def _load_map_trace(self, drive):
    trace = drive.get('trace', [])
    if not trace or len(trace) < 2:
      self._cleanup_map()
      return
    if self.map_renderer is None:
      from route_map import RouteMapRenderer
      self.map_renderer = RouteMapRenderer()
    self.map_renderer.load_trace(trace)

  def _cleanup_map(self):
    if self.map_renderer:
      self.map_renderer.cleanup()
      self.map_renderer = None

  def _fetch_stats(self):
    if self._fetching or not self._dongle_id:
      return
    self._fetching = True
    threading.Thread(target=self._do_fetch, daemon=True).start()

  def _do_fetch(self):
    try:
      url = f"{COD_BASE}/v1.1/devices/{self._dongle_id}/stats"
      req = urllib.request.Request(url, headers={"Accept": "application/json"})
      with urllib.request.urlopen(req, timeout=10) as resp:
        self._stats = json.loads(resp.read())
    except Exception:
      pass
    finally:
      self._fetching = False

  def _render(self, rect: rl.Rectangle):
    self._maybe_load_vehicle()
    rl.draw_rectangle_rounded(rect, 0.025, 10, BG_COLOR)

    x = rect.x + 56
    w = rect.width - 112

    font_bold = gui_app.font(FontWeight.BOLD)
    font_normal = gui_app.font(FontWeight.NORMAL)

    # Stats blocks — bottom-aligned with padding
    # Each row: label(36) + gap(4) + value(68) + unit_gap(4) + unit(40) = ~152
    ROW_HEIGHT = 152
    PADDING = 40
    bottom = rect.y + rect.height - PADDING
    # Past 7 Days at bottom
    week_y = bottom - ROW_HEIGHT
    self._render_stats_row(x, week_y, w, "Past 7 Days", "week", font_bold, font_normal)
    stats_top = week_y
    # Last Drive above with same padding
    if self._last_drive:
      drive_y = week_y - PADDING - ROW_HEIGHT
      self._render_last_drive_row(x, drive_y, w, font_bold, font_normal)
      stats_top = drive_y

    # Vehicle info header — sits just above the stats (the column is full height since
    # openpilot 1.0 dropped the mode button, so centring it in the top zone left a large gap)
    if self._fingerprint:
      self._render_vehicle_header(x, w, stats_top - HEADER_GAP, rect.y + 32, font_bold)

  def _render_vehicle_header(self, x, w, bottom_y, top_limit, font_bold):
    """Render brand icon + model name, centred horizontally, bottom edge at bottom_y
    (never above top_limit)."""

    display_name = self._fingerprint.replace('_', ' ')

    if self._brand_texture is not None:
      # Icon above text, both centered
      icon_w = self._brand_texture.width
      icon_h = self._brand_texture.height
      text_size = measure_text_cached(font_bold, display_name, 52)
      total_h = icon_h + 16 + text_size.y
      icon_y = max(top_limit, bottom_y - total_h)
      icon_x = x + (w - icon_w) / 2
      rl.draw_texture_pro(
        self._brand_texture,
        rl.Rectangle(0, 0, self._brand_texture.width, self._brand_texture.height),
        rl.Rectangle(icon_x, icon_y, icon_w, icon_h),
        rl.Vector2(0, 0), 0, rl.WHITE,
      )
      text_x = x + (w - text_size.x) / 2
      text_y = icon_y + icon_h + 16
      rl.draw_text_ex(font_bold, display_name, rl.Vector2(text_x, text_y), 52, 0, VALUE_COLOR)
    else:
      text_size = measure_text_cached(font_bold, display_name, 52)
      text_x = x + (w - text_size.x) / 2
      text_y = max(top_limit, bottom_y - text_size.y)
      rl.draw_text_ex(font_bold, display_name, rl.Vector2(text_x, text_y), 52, 0, VALUE_COLOR)

  def _render_stats_row(self, x, y, w, label, stats_key, font_bold, font_normal) -> float:
    """Render a compact stats row with label. Returns y for next row."""
    rl.draw_text_ex(font_normal, tr(label), rl.Vector2(x, y), 36, 0, LABEL_COLOR)
    y += 40

    if self._stats is None:
      rl.draw_text_ex(font_normal, tr("loading..."), rl.Vector2(x, y), 36, 0, LABEL_COLOR)
      return y + 80

    data = self._stats.get(stats_key, {})
    routes = data.get("routes", 0)
    distance_m = data.get("distance_m", 0)
    minutes = data.get("minutes", 0)
    engaged_m = data.get("engaged_m", 0)
    total_m_eng = data.get("total_m_with_engagement", 0)
    if self._is_metric:
      distance = distance_m / 1000
      dist_unit = tr("km")
    else:
      distance = distance_m / 1609.344
      dist_unit = tr("mi")

    eng_pct = f"{engaged_m / total_m_eng * 100:.0f}%" if total_m_eng > 0 else "—"
    stats_row = [
      (f"{distance:.0f}", dist_unit),
      (hours_text(minutes), tr("Hours")),
      (str(routes), tr("Drives")),
      (eng_pct, tr("Engaged")),
    ]

    self._draw_stat_cols(x, y, w, stats_row, font_bold, font_normal)
    return y + 110

  def _render_last_drive_row(self, x, y, w, font_bold, font_normal) -> float:
    """Render last drive stats as a compact row. Returns y for next row."""
    rl.draw_text_ex(font_normal, tr("Last Drive"), rl.Vector2(x, y), 36, 0, LABEL_COLOR)
    y += 40

    d = self._last_drive
    distance_m = d.get('distance_m', 0)
    duration_s = d.get('duration_s', 0)
    engaged_m = d.get('engaged_m')  # None on pre-distance .last_drive.json
    engaged_s = d.get('engaged_s', 0)

    if self._is_metric:
      dist_val = distance_m / 1000
      dist_unit = tr("km")
    else:
      dist_val = distance_m / 1609.344
      dist_unit = tr("mi")

    dur_min = duration_s / 60
    if dur_min >= 60:
      dur_text = f"{dur_min / 60:.1f}"
      dur_unit = tr("Hours")
    else:
      dur_text = f"{dur_min:.0f}"
      dur_unit = tr("Min")

    # Distance-based engagement %. Fall back to time-based for pre-distance
    # .last_drive.json files (one drive of staleness across the upgrade).
    if engaged_m is not None and distance_m > 0:
      pct_text = f"{min(engaged_m / distance_m, 1.0) * 100:.0f}%"
    elif duration_s > 0:
      pct_text = f"{min(engaged_s / duration_s, 1.0) * 100:.0f}%"
    else:
      pct_text = "—"

    stats_row = [
      (f"{dist_val:.1f}", dist_unit),
      (dur_text, dur_unit),
      (pct_text, tr("engaged")),
    ]
    fuel = fuel_cell(d, self._fuel)
    if fuel is not None:
      stats_row.append(fuel)

    self._draw_stat_cols(x, y, w, stats_row, font_bold, font_normal)
    return y + 110

  @staticmethod
  def _draw_stat_cols(x, y, w, cols, font_bold, font_normal):
    from openpilot.system.ui.lib.text_measure import measure_text_cached
    sizes = [(measure_text_cached(font_bold, value, 68).x, measure_text_cached(font_normal, unit, 40).x) for value, unit in cols]
    centers = column_centers(x, w, [max(size) for size in sizes])
    for (value, unit), (val_w, unit_w), center in zip(cols, sizes, centers, strict=True):
      rl.draw_text_ex(font_bold, value, rl.Vector2(center - val_w / 2, y), 68, 0, VALUE_COLOR)
      rl.draw_text_ex(font_normal, unit, rl.Vector2(center - unit_w / 2, y + 72), 40, 0, LABEL_COLOR)
