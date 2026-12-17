"""Hook handlers for UI customizations.

Registers the Driving and Plugins settings panels, replaces PrimeWidget
with DriveStatsWidget, and wires up the ecosystem update badge. The onroad
overlay hook draws the brand emblem (where the experimental-mode button used to
be) and then the road info label.
"""

_drive_tracker = None
_driving_key = None
_plugins_key = None

OFFROAD_FPS = 20
ONROAD_FPS = 60
_last_started = None  # track transitions to avoid calling set_target_fps every frame


def on_settings_extend(default, settings):
  from driving_panel import DrivingLayout
  from plugins_panel import PluginsLayout

  global _driving_key, _plugins_key
  _driving_key = settings.add_panel("Driving", DrivingLayout())
  _plugins_key = settings.add_panel("Plugins", PluginsLayout())


def on_render_overlay(default, content_rect):
  """ui.render_overlay: a plugin gets one callback per hook, so both of ui_mod's overlays run from here."""
  import brand_emblem
  import road_info_overlay
  try:
    brand_emblem.on_render_overlay(default, content_rect)
  except Exception:
    pass
  road_info_overlay.on_render_overlay(default, content_rect)
  return default


def on_home_extend(default, home):
  from drive_stats import DriveStatsWidget
  from route_map_widget import RouteMapWidget
  stats = DriveStatsWidget()
  home.set_left_widget(RouteMapWidget(stats))
  home.set_right_widget(stats)

  def _eco_count():
    try:
      from openpilot.selfdrive.plugins.update_checker import get_update_status
      return sum(1 for v in get_update_status().values() if v)
    except Exception:
      return 0

  home.set_eco_update_checker(_eco_count)


def on_main_extend(default, main):
  if _driving_key is not None:
    main.set_default_settings_panel(_driving_key)
  if _plugins_key is not None:
    main.get_home_layout().set_plugins_callback(
      lambda: main.open_settings(_plugins_key))


def on_state_tick(default, sm):
  global _drive_tracker, _last_started
  if _drive_tracker is None:
    try:
      from drive_tracker import DriveTracker
      _drive_tracker = DriveTracker()
    except Exception:
      _drive_tracker = False
  if _drive_tracker:
    _drive_tracker.tick(sm)

  # Throttle FPS: 20 offroad (home screen is static), 60 onroad (smooth HUD)
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state
    started = ui_state.started
    if started != _last_started:
      _last_started = started
      from openpilot.system.ui.lib.application import gui_app
      gui_app.set_target_fps(ONROAD_FPS if started else OFFROAD_FPS)
  except Exception:
    pass


def on_state_subscriptions(services):
  if 'pluginBusLog' not in services:
    services.append('pluginBusLog')
  return services


def on_health_check(acc, **kwargs):
  return {**acc, "ui_mod": {"status": "ok"}}
