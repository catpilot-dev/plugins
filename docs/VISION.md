# Plugin Architecture — Vision

> This document describes the long-term goal. The architecture is validated on
> a BMW E90 with Comma 3 (AGNOS 12.8) and Orange Pi 5 Plus (RK3588).

## The Problem

Every openpilot fork (FrogPilot, sunnypilot, DragonPilot, car-specific forks)
maintains thousands of lines of diff against upstream comma. Each upstream
release triggers a painful rebase across the main repo and forked submodules.
Features developed in one fork are inaccessible to users of another.

## The Idea

A plugin architecture that turns forks into composable, drop-in modules:

- **One upstream openpilot** with a small set of hook points
- **N independent plugins** that extend behavior without modifying core code
- **Users mix and match** — install only what they need

## What Plugins Can Replace

| Today (forked) | Tomorrow (plugin) |
|---|---|
| Fork opendbc + panda for unsupported car | Car interface plugin (BMW, Rivian, Porsche, ...) |
| Fork selfdrive for custom features | Hook plugins (lane centering, speed limits, ...) |
| Fork UI for custom HUD elements | UI overlay plugin |
| Fork manager for custom processes | Process plugin (speedlimitd, dashcam manager, ...) |
| Maintain N diverging forks | One upstream + N plugins |

## Hook Points

Hook call sites exist across controls, car, planning, device
health, and UI — plus plugin-dispatched hooks (e.g. car plugins populate
ui_mod's Driving panel). See `docs/HOOK_INTEGRATION_POINTS.md` for the
authoritative list.

## Who Benefits

- **Car porters**: Ship a car plugin instead of maintaining a full fork
- **Feature developers**: Write a self-contained plugin, works on any fork that has the hook points
- **End users**: Install plugins like apps — no git knowledge required
- **Upstream comma**: Could adopt the hook points (minimal, zero-overhead) and let the community extend via plugins instead of forks

## Upstream Surface Area

For true plug-and-play, a small set of changes would need to exist in upstream
openpilot. These fall into two categories.

### 1. Plugin framework (new files, one-time)

A self-contained package, `openpilot/selfdrive/plugins/`, plus its entries in the
manager (`manager.py`, `process_config.py`):

| File | Purpose |
|------|---------|
| `hooks.py` | HookRegistry: register callbacks, dispatch with fail-safe |
| `registry.py` + `manifest.py` | Scan `/data/plugins-runtime/`, parse plugin.json, lazy-load hook callbacks |
| `builder.py` | Boot-time cereal injection (see below) |
| `plugind.py`, `api.py`, `update_checker.py` | Plugin process supervision, health checks, REST API, update check |
| `plugin_bus.py` | ZMQ pub/sub between plugins |

Zero overhead when no plugins installed — `hooks.run()` returns the default
value immediately if no callbacks are registered (~50ns).

### 2. Hook call sites (~2-3 lines each)

Each hook point is a single `hooks.run()` call inserted at the right place.
These are the minimal touch points in upstream code:

| File | Hook(s) | Lines added |
|------|---------|-------------|
| `openpilot/selfdrive/controls/controlsd.py` | `controls.lat_controller_init`, `controls.curvature_correction`, `controls.post_actuators` | 6 |
| `openpilot/selfdrive/controls/lib/longitudinal_planner.py` | `planner.v_cruise`, `planner.curve_speed_enabled` | ~14 |
| `openpilot/selfdrive/selfdrived/selfdrived.py` | `selfdrived.events_filter`, `selfdrived.not_running_filter` | 6 |
| `openpilot/selfdrive/car/card.py` | `car.post_fingerprint`, `car.v_cruise_update`, `car.cruise_initialized`, `car.v_cruise_updated` | ~8 |
| `openpilot/selfdrive/ui/onroad/augmented_road_view.py` | `ui.render_overlay` | 2 |
| `openpilot/selfdrive/ui/onroad/hud_renderer.py` | `ui.hud_set_speed_override` | 3 |
| `openpilot/selfdrive/ui/ui_state.py` | `ui.state_subscriptions`, `ui.state_tick` | 4 |
| `openpilot/selfdrive/ui/layouts/settings/settings.py` | `ui.network_settings_extend`, `ui.settings_extend` | 4 |
| `openpilot/selfdrive/ui/layouts/settings/software.py` | `ui.software_settings_extend` | 2 |
| `openpilot/selfdrive/ui/layouts/main.py` | `ui.main_extend` | 2 |
| `openpilot/selfdrive/ui/layouts/home.py` | `ui.home_extend` | 2 |
| `openpilot/system/ui/lib/application.py` | `ui.pre_end_drawing`, `ui.post_end_drawing` | 4 |
| `openpilot/selfdrive/plugins/plugind.py` | `device.health_check` (dispatched by the framework itself) | — |
| `openpilot/cereal/custom.capnp`, `log.capnp`, `services.py` | (plugin schemas and services, injected on the device, not committed) | — |

That is the hook part of the diff; catpilot's own `DESIGN.md` lists everything
else the fork changes. Plugin cereal changes are injected on the device — no static upstream patch needed. Car interfaces
register by monkey-patching at plugin load, so opendbc needs **zero** changes.
Hooks nobody uses are removed again; see *Removed hooks* in
`docs/HOOK_INTEGRATION_POINTS.md`.

### What stays outside upstream

Everything else lives in `plugins/` and requires zero upstream changes:

- All plugin code (car interfaces, features, UI overlays, processes)
- Plugin manifests (plugin.json)
- Plugin documentation (README.md per plugin)
- Plugin-specific params defaults and configuration

### Boot-Time JIT Builder (`builder.py`)

Instead of carrying cereal patches in the fork, a **plugin-aware build step at
boot** reduces them to one call: `manager_init()` runs `builder.build()` before
any process imports cereal.

#### How it works

```
Boot → install.sh → scons → manager_init: builder → plugind + openpilot processes
```

1. The builder reads `/data/plugins-runtime/*/plugin.json`; a plugin is enabled
   unless its directory holds a `.disabled` marker file
2. **capnp schemas**: writes the enabled plugins' slot structs into the reserved
   structs of `custom.capnp` and renames their event fields in `log.capnp`
   (`install.sh` does the same earlier in the boot, before scons)
3. **services.py**: appends service registrations from plugin manifests
4. **params**: writes missing defaults to `/data/plugins-runtime/<id>/data/`
5. openpilot processes start with everything in place; `plugind` starts the
   plugins' own processes, and each process loads its hook callbacks on its
   first `hooks.run()` call

Enable/disable a plugin → `.disabled` marker → reboot → the builder rebuilds →
next drive runs with the new configuration.

### Adoption path

1. **Thin patch**: Maintain the hook call sites on top of upstream ✅
2. **After C3 validation**: Boot-time JIT builder to eliminate the cereal patches ✅ (`builder.py`)
3. **Proven at scale**: Propose the framework + hook call sites to comma
4. **If accepted**: Zero upstream diff — `git clone commaai/openpilot && cp -r plugins/ .` and drive

The key selling point to comma: these hook points cost nothing when unused,
but eliminate the need for hundreds of forks that each carry thousands of
lines of unmaintainable diff.

---

## Status

Proven on Comma 3 (AGNOS 12.8) and Orange Pi 5 Plus (RK3588):
- bmw_e9x_e8x (car interface + safety + DCC control)
- c3_compat (AGNOS 12.8 compat: DRM display, venv_sync, boot patches, watchdog)
- speedlimitd (speed limit fusion + curve speed control; OSM data from its local
  tile reader. The separate mapd plugin was removed on 2026-11-21)
- model_selector (runtime model swapping)
- bus_logger (plugin bus capture for logging)
- screen_capture (tap-to-capture screenshots)
- ui_mod (custom UI panels: Driving, Plugins, drive stats, route map)

Validated:
- ✅ Overnight stability (10+ hours continuous operation)
- ✅ scons build on AGNOS 12.8 and RK3588 (Ubuntu 22.04)
- ✅ venv_sync for automatic Python package management
- ✅ connect_on_device integration (port 80, OTA updates, plugin management)
- ✅ catpilot diff stays small (plugin framework, hook call sites and what its `DESIGN.md` lists)
