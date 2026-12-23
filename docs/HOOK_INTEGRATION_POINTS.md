# Hook Integration Points

## Quick Reference

- Every hook call site in catpilot (selfdrive + system) on openpilot 1.0 is in the tables below, plus the plugin-dispatched hooks
- **Zero overhead** when no plugins registered (~50ns per call)
- **Fail-safe**: plugin exceptions revert to default value, log error, skip remaining plugins
- **Lazy loading**: each process loads plugins on first `hooks.run()` call

The "Plugin" column names the in-repo consumer(s); "(available)" means the
call site exists but no current plugin registers on it.

---

## Hook Points by Category

### Controls & Car

| Hook | File | Plugin | Signature |
|------|------|--------|-----------|
| `controls.lat_controller_init` | `openpilot/selfdrive/controls/controlsd.py` | bmw_e9x_e8x | `(None, LaC, CP) → None` (void, one-shot at init) |
| `controls.curvature_correction` | `openpilot/selfdrive/controls/controlsd.py` | (available) | `(curvature, model_v2, v_ego, lane_changing, lat_delay=) → curvature` |
| `controls.post_actuators` | `openpilot/selfdrive/controls/controlsd.py` | bmw_e9x_e8x | `(None, actuators, CS, long_plan) → None` (void) |
| `car.cruise_initialized` | `openpilot/selfdrive/car/card.py` | bmw_e9x_e8x | `(None, v_cruise_helper, CS_prev) → None` (void) |
| `car.post_fingerprint` | `openpilot/selfdrive/car/card.py` | bmw_e9x_e8x | `(None, CP, can_recv, can_send) → None` (void, result ignored). Runs once in `Car.__init__` after fingerprinting and before `FirmwareQueryDone`, while pandad still holds the panda in ELM327 safety (0x600–0x6FF 11-bit TX allowed). `can_recv(wait_for_one=False) -> list[list[CanData]]`, `can_send(list[CanData])`. Not called when `CI` is injected. bmw_e9x_e8x (`dtc_scan.on_post_fingerprint`) reads the BMW fault memories and runs a queued clear here; capped at 3.0 s, default off (`data/DtcScan`) |
| `car.v_cruise_update` | `openpilot/selfdrive/car/card.py` | speedlimitd | `(None, v_cruise_helper, CS, enabled, prev_enabled) → None` (void). Runs BEFORE the stock set-speed step (`update_v_cruise`): a callback may seed `v_cruise_helper.v_cruise_kph` / `v_cruise_cluster_kph`, and a button press then steps from the seeded value. speedlimitd seeds its MAX while engaged |
| `car.v_cruise_updated` | `openpilot/selfdrive/car/card.py` | speedlimitd | `(None, v_cruise_helper, CS, enabled, prev_enabled) → None` (void). Runs AFTER the stock step and after `car.cruise_initialized`, before `CS.vCruise` is written: a callback sees the stock result and may amend the helper. speedlimitd uses it to notice a driver change of its seeded set speed |
| `selfdrived.events_filter` | `openpilot/selfdrive/selfdrived/selfdrived.py` | bmw_e9x_e8x | `(None, events, CS, CS_prev, enabled) → None` (void). bmw_e9x_e8x also uses it to strip 1.0's `startupCruiseCanceled` |
| `selfdrived.not_running_filter` | `openpilot/selfdrive/selfdrived/selfdrived.py` | c3_compat | `(not_running, ) → subset of not_running` (frozenset; anything else is ignored) |
| `desire.lane_change_confirm` | `openpilot/selfdrive/controls/lib/desire_helper.py` (in modeld) | bmw_e9x_e8x | `(False, carstate, lateral_active) → bool`. Called on every `DesireHelper.update` (20 Hz) whatever the lane-change state, so a callback can count time by calls. Only an explicit `True` acts: it stands in for the driver's steering press in `preLaneChange`; the blinker, speed, steering-control and blind-spot checks still apply. One extra call in `__init__` (empty `CarState`, `lateral_active=False`) loads the plugins in modeld before its first frame, so every hook module must be importable there. bmw_e9x_e8x: Auto Lane Change, default off (`data/AutoLaneChange`) |

### Planning

| Hook | File | Plugin | Signature |
|------|------|--------|-----------|
| `planner.v_cruise` | `openpilot/selfdrive/controls/lib/longitudinal_planner.py` | speedlimitd | `(v_cruise, v_ego, sm) → v_cruise` |
| `planner.curve_speed_enabled` | `openpilot/selfdrive/controls/lib/longitudinal_planner.py` | speedlimitd | `(True, sm) → bool`. Only an explicit `False` drops upstream's CurveSpeed offset (speedlimitd owns curve speed while its Driving-panel toggle is ON and its daemon vouches for its caps); anything else leaves it on |

### Device Health

| Hook | File | Plugin | Signature |
|------|------|--------|-----------|
| `device.health_check` | `openpilot/selfdrive/plugins/plugind.py` | all plugins | `(acc, sm=) → acc` (accumulator dict `{plugin: status}`) |

Every plugin registers here; plugind aggregates the returned dict into the
plugin health report.

### UI — Onroad

| Hook | File | Plugin | Signature |
|------|------|--------|-----------|
| `ui.render_overlay` | `openpilot/selfdrive/ui/onroad/augmented_road_view.py` | speedlimitd, ui_mod, bmw_e9x_e8x, screen_capture, c3_compat | `(None, content_rect) → None` (void) |
| `ui.hud_set_speed_override` | `openpilot/selfdrive/ui/onroad/hud_renderer.py` | speedlimitd | `(None, max_color, set_speed_color, set_speed, is_metric) → override` |

`ui.render_overlay` is called each frame inside scissor mode, after HUD
render and before the alert renderer. Render pipeline order:

1. Camera view (base)
2. model_renderer (path, lane lines, lead)
3. hud_renderer (MAX box, speed)
4. **ui.render_overlay** (plugin overlays)
5. alert_renderer (critical alerts, always topmost)
6. driver_state_renderer (driver monitoring)

### UI — State & Frame

| Hook | File | Plugin | Signature |
|------|------|--------|-----------|
| `ui.state_subscriptions` | `openpilot/selfdrive/ui/ui_state.py` | ui_mod | `(services_list) → services_list` (one-shot at init) |
| `ui.state_tick` | `openpilot/selfdrive/ui/ui_state.py` | ui_mod, bmw_e9x_e8x | `(None, sm) → None` (void, every UI frame) |
| `ui.pre_end_drawing` | `openpilot/system/ui/lib/application.py` | screen_capture, c3_compat, bmw_e9x_e8x | `(None) → None` (void, before `rl.end_drawing()`; the CPU framebuffer is complete) |
| `ui.post_end_drawing` | `openpilot/system/ui/lib/application.py` | screen_capture | `(None) → None` (void, after `rl.end_drawing()`) |

Since 1.0 the UI renders on the CPU (`raylib_nb`): `gui_app.screen_frame()` returns the
framebuffer as an `(h, w, 4)` uint8 RGBA numpy view, rows bottom-up, overwritten by the
next frame (copy it). There is no render texture. Mouse positions are `MousePos`; build
`rl.Vector2(p.x, p.y)` for raylib calls.

### UI — Layout Extension

| Hook | File | Plugin | Signature |
|------|------|--------|-----------|
| `ui.main_extend` | `openpilot/selfdrive/ui/layouts/main.py` | ui_mod | `(None, main_layout) → None` (void) |
| `ui.home_extend` | `openpilot/selfdrive/ui/layouts/home.py` | ui_mod | `(None, home_layout) → None` (void). `set_left_widget`, `set_right_widget` (the whole right column since 1.0), `set_plugins_callback`, `set_eco_update_checker` |

### UI — Settings Extension

| Hook | File | Plugin | Signature |
|------|------|--------|-----------|
| `ui.network_settings_extend` | `openpilot/selfdrive/ui/layouts/settings/settings.py` | (available) | `(None, net_ui) → None` (void) |
| `ui.settings_extend` | `openpilot/selfdrive/ui/layouts/settings/settings.py` | ui_mod | `(None, settings_layout) → None` (void) |
| `ui.software_settings_extend` | `openpilot/selfdrive/ui/layouts/settings/software.py` | model_selector | `(None, software_layout) → None` (void) |

`ui.settings_extend` is called during `SettingsLayout.__init__`. The
`ui_mod` plugin uses it to inject custom panels (Driving, Plugins) into the
settings sidebar. Vehicle-specific rows render inside the Driving panel via
the plugin-dispatched `ui.vehicle_settings` hook (below).

### Plugin-dispatched hooks

Hooks can also be dispatched *by plugins* through the same registry —
catpilot itself has no call site:

| Hook | Dispatched by | Provider | Signature |
|------|--------------|----------|-----------|
| `ui.vehicle_settings` | ui_mod (Driving panel) | bmw_e9x_e8x, speedlimitd | `(items, CP) → items` |

This is the pattern for car-specific settings: ui_mod owns the panel, car
plugins contribute rows. speedlimitd contributes its brand-independent
"Curve Speed (speedlimitd)" toggle the same way.

---

## Removed hooks

Documented here so old manifests and examples aren't mistaken for current
API.

0.11 rebase: `desire.pre_lane_change`, `desire.post_lane_change`,
`selfdrived.alert_registry`, `selfdrived.events`, `webrtc.session_factory`,
`webrtc.app_routes`, `webrtc.session_started`, `webrtc.session_ended`,
`car.register_interfaces`, `car.panda_status`. Car interfaces now register
by monkey-patching at plugin load (see `bmw_e9x_e8x`), not through a
car_helpers hook.

Removed because no plugin registered on them: `desire.post_update`,
`planner.subscriptions`, `torqued.allowed_cars`, `ui.connectivity_check`,
`ui.hud_speed_color`. Their files (`desire_helper.py`, `plannerd.py`,
`torqued.py`, `sidebar.py`) are back to the upstream source.

1.0 rebase: `ui.onroad_exp_button` (openpilot 1.0 deleted the experimental-mode
buttons; e2e is always on). `planner.e2e_accel` lost its experimental-mode gate.

Removed 2026-12-22 with the pace_lift plugin, their only user: `planner.accel_boost_enabled`
and `planner.e2e_accel`. Upstream's AccelBoost is always applied.

---

## Plugin Manifest Hook Declaration

```json
{
  "hooks": {
    "planner.v_cruise": {
      "module": "planner_hook",
      "function": "on_v_cruise",
      "priority": 50
    }
  }
}
```

- **module**: Python module within the plugin directory (relative to plugin root)
- **function**: Callable name within that module; receives `(current_value, *args)`
- **priority**: Lower number runs first (default 50); hooks chain in priority order

---

## Hook Performance

| Scenario | Latency |
|----------|---------|
| No plugins registered | ~50ns |
| 1 plugin callback | ~200ns |
| 3 plugin callbacks | ~500ns |
| 100Hz control loop budget | 10,000,000ns |

All scenarios are negligible vs the 10ms control loop cycle.

---

## Fail-Safe Behavior

```python
def run(self, hook_name: str, default, *args, **kwargs):
    self._ensure_loaded()  # Lazy per-process plugin discovery

    callbacks = self._hooks.get(hook_name)
    if not callbacks:
      return default       # No plugins → immediate return (~50ns)

    result = default
    for priority, plugin_name, callback in callbacks:
      try:
        result = callback(result, *args, **kwargs)
      except Exception:
        cloudlog.exception(f"Plugin '{plugin_name}' hook '{hook_name}' failed, returning default")
        return default     # Any error → revert to default, skip rest of chain
    return result
```

If a plugin throws an exception:
1. Error is logged to cloudlog with full traceback
2. Default value is returned (as if no plugins were registered)
3. Remaining plugins in the chain are skipped for that call
4. Openpilot continues operating normally — no crash, no control interruption
