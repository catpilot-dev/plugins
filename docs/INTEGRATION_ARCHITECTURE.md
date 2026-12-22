# Plugin Integration Architecture

## Overview

**Status**: IMPLEMENTED AND VALIDATED
**Base**: catpilot (openpilot fork with plugin hook points)
**Devices**: Comma 3 (TICI/AGNOS), RK3588 (Orange Pi 5 Plus)

---

## Repository Layout

### catpilot (`~/catpilot-dev/catpilot/` → `catpilot-dev/catpilot`)

Fork of openpilot with the plugin framework built-in. Contains:

- `openpilot/selfdrive/plugins/hooks.py` — HookRegistry: register, run, fail-safe
- `openpilot/selfdrive/plugins/registry.py` — PluginRegistry: manifest scanning, enable/disable, lazy per-process load
- `openpilot/selfdrive/plugins/manifest.py` — plugin.json parsing/validation
- `openpilot/selfdrive/plugins/plugind.py` — Boot-time plugin manager process (also dispatches `device.health_check`)
- `openpilot/selfdrive/plugins/builder.py` — Boot-time capnp/services injection and param defaults
- `openpilot/selfdrive/plugins/plugin_bus.py` — ZMQ IPC pub/sub (PluginPub/PluginSub)
- `openpilot/selfdrive/plugins/api.py`, `update_checker.py` — localhost REST API for COD (plugin list, enable/disable), plugins-repo update check
- Hook call sites in: controlsd, selfdrived, card, longitudinal_planner, ui layouts, ui_state, hud/onroad renderers, application — listed in `HOOK_INTEGRATION_POINTS.md`

No `plugins/` directory — all plugin code lives in the plugins repo.

### plugins (`~/catpilot-dev/plugins/` → `catpilot-dev/plugins`, branches `dev`, `main` and one `release-vX.Y.Z` per catpilot release)

Hooks-only plugins. No framework code, no overlays. Works on both C3 and RK3588 via `device_filter`.

```
plugins/
  install.sh              # Deploy plugins to /data/plugins-runtime/; install cereal slots
  install.d/              # Helpers sourced by install.sh (mapd_migration.sh, retire_plugins.sh, ...)
  plugins/
    config.py             # Shared path config; deployed to /data/plugins-runtime/config.py
    fonts.py              # Shared font helper; deployed next to config.py
    custom_capnp.py       # Injects plugin schemas into catpilot's cereal (run by install.sh)
    services.py           # Injects plugin services into cereal/services.py (run by install.sh)
    bmw_e9x_e8x/          # BMW E8x/E9x car interface (monkey-patch registration)
    bus_logger/           # Plugin bus capture for logging
    c3_compat/            # Comma 3 AGNOS compatibility (boot patches, venv_sync)
    model_selector/       # Runtime driving model swapping
    screen_capture/       # Tap-to-capture screenshots
    speedlimitd/          # Speed limit fusion (process + hook); reads OSM data from local tiles
    ui_mod/               # Custom UI panels: Driving, Plugins, drive stats, route map
  infra/installer/        # install.catpilot.dev Worker
  logos/                  # Car brand emblems and icons
  tools/                  # Maintainer tools (PC only)
  docs/                   # This documentation
```

OSM data comes only from speedlimitd's local tile reader (`osm_query.OsmTileReader`).
The `mapd` plugin, which ran the external pfeiferj/mapd binary, was removed on
2026-11-21; install.sh migrates devices that still carry it
(`install.d/mapd_migration.sh`: revert its cereal slots 17-19, then delete the
runtime dir).

### connect-on-device (`~/catpilot-dev/connect-on-device/` → `catpilot-dev/connect-on-device`)

Web app for device management. Served directly on port 80 (`setup_service.sh` gives Python `cap_net_bind_service`); port 8082 also answers, for old bookmarks. Works on both C3 and RK3588.

---

## Runtime Layout on Device

```
/data/openpilot/            # catpilot (git clone, branch release-vX.Y.Z or dev)
  openpilot/selfdrive/plugins/  # Hook system + plugind (built-in to catpilot)

/data/plugins/              # Plugins source repo (git clone, same branch as catpilot)
  plugins/
    config.py               # Source; copied to /data/plugins-runtime/config.py

/data/plugins-runtime/      # Deployed plugin runtime (written by install.sh)
  config.py                 # Shared path config — importable by all plugins
  fonts.py                  # Shared font helper
  <plugin id>/              # One directory per plugin in plugins/
    data/                   # Plugin-specific param storage (plugin_data_dir()); kept across reinstalls
    .disabled / .enforced   # Markers: user switched it off / locked on

/data/connect-on-device/    # COD repo (git clone)
```

---

## Shared Config (`plugins/config.py`)

All plugins import path constants from `config.py` via sys.path trick:

```python
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import PLUGINS_RUNTIME_DIR, PLUGINS_REPO_DIR, plugin_data_dir, read_plugin_param
```

This import works in both:
- Source repo: `__file__` = `plugins/plugins/<id>/something.py` → parent of parent = `plugins/plugins/`
- On device: `__file__` = `/data/plugins-runtime/<id>/something.py` → parent of parent = `/data/plugins-runtime/`

**Path constants** (all overridable via env var for testing):

| Constant | Default |
|----------|---------|
| `OPENPILOT_DIR` | `/data/openpilot` |
| `PLUGINS_RUNTIME_DIR` | `/data/plugins-runtime` |
| `PLUGINS_REPO_DIR` | `/data/plugins` |
| `PARAMS_DIR` | `/data/params/d` |
| `MEDIA_DIR` | `/data/media` |

**Helpers**: `plugin_data_dir(plugin_id)` → `Path(PLUGINS_RUNTIME_DIR) / plugin_id / "data"`

---

## Plugin Params

Plugin params are **NOT** in `params_keys.h`. Using `Params().get()` for unknown keys throws `UnknownKeyName`. All plugin params use raw file I/O via `config.py` helpers:

```python
from config import read_plugin_param, write_plugin_param

# Read: returns '' if not set
value = read_plugin_param("speedlimitd", "CurveSpeedEnabled")

# Write
write_plugin_param("speedlimitd", "CurveSpeedEnabled", "1")
```

Files are stored at `/data/plugins-runtime/<id>/data/<key>`.

---

## Plugin Manifest Format

speedlimitd's manifest, shortened:

```json
{
  "id": "speedlimitd",
  "name": "Speed Limit Daemon",
  "version": "1.0.0",
  "type": "hybrid",
  "min_openpilot": "1.0.0",
  "max_openpilot": "1.0.99",
  "hooks": {
    "planner.v_cruise": {
      "module": "planner_hook",
      "function": "on_v_cruise",
      "priority": 50
    }
  },
  "processes": [
    {"name": "speedlimitd", "module": "speedlimitd", "condition": "only_onroad", "requires": {}}
  ],
  "params": {
    "CurveSpeedEnabled": {"type": "bool", "default": true, "label": "...", "desc": "..."}
  }
}
```

A plugin that publishes its own cereal message adds two more top-level keys
(bus_logger's, shortened):

```json
{
  "cereal": {
    "slots": {
      "1": {
        "struct_name": "PluginBusLog",
        "event_field": "pluginBusLog",
        "schema_file": "cereal/slot1.capnp"
      }
    }
  },
  "services": {
    "pluginBusLog": [true, 5.0, 1]
  }
}
```

Key fields:
- **min_openpilot / max_openpilot**: the plugin does not load on a catpilot outside this range
- **device_filter**: device types the plugin loads on (`tici` comma three, `tizi` comma 3X, `mici` comma four); omit for all devices
- **processes**: daemons plugind spawns and supervises. `condition` is `always_run` (default), `only_onroad` (started when the device goes onroad, stopped when it goes offroad) or `only_offroad`; `requires` lists cereal services that must exist before the process is started
- **cereal.slots**: an object keyed by custom capnp slot number, 0-19 (must be unique per plugin). `schema_file` holds the struct's fields only, without the `struct` line
- **cereal.standalone_schema**: file with supporting types, appended to `custom.capnp`
- **cereal.safety_models**: `{name: ordinal}` added to `car.capnp`'s SafetyModel enum by install.sh
- **cereal.event_names**: `{name: ordinal}`, meant for the `log.capnp` EventName enum. No plugin uses it, and on openpilot 1.0 install.sh adds no new entry (the line it inserts after has moved)
- **services**: `{name: [should_log, frequency, decimation]}`, added to `cereal/services.py`
- **params**: `default` is written to the plugin's `data/` dir when the file is missing. A param with a `desc` is listed in Connect-on-Device; the on-device Settings show only the rows a plugin adds itself

---

## Boot Flow

```
launch_chffrplus.sh
  └─ apply a finished openpilot update, if one is staged
  └─ /data/plugins/install.sh
       └─ copy plugins to /data/plugins-runtime/
       └─ inject plugin schemas and services into cereal
  └─ first_boot_setup.sh   (only until it completes: clone plugins, download COD)
  └─ c3_compat/boot_patch.sh   (comma three only)
  └─ /data/connect-on-device/setup_service.sh
       └─ python server.py &   (COD web app, port 80)
  └─ build.py (scons)
  └─ openpilot manager
       └─ manager_init() → builder.py, before any process imports cereal
            └─ patch custom.capnp / log.capnp with plugin cereal slots
            └─ register services in services.py
            └─ write missing param defaults to /data/plugins-runtime/<id>/data/
       └─ plugind
            └─ start and supervise plugin processes (speedlimitd, bus_logger)
            └─ health checks, REST API, update check, .needs_restart
       └─ controlsd, plannerd, card, ui, ...
            └─ hooks._ensure_loaded() on first hooks.run() call
                 └─ PluginRegistry.discover() + load_enabled()
                 └─ plugin hook callbacks registered in this process
```

---

## Plugin: c3_compat

Comma 3 hardware compatibility for AGNOS 12.8. Device filter: `tici`.

**boot_patch.sh** (sourced by the launcher after the plugin install, before the build; openpilot 1.0; comma three only, a no-op on any other device):
1. pycapnp pin and cache symlinks: `~/.cache/pip` + `~/.cache/tinygrad` → `/data/cache/` (100MB /home overlay)
2. **venv_sync.py**: sync Python packages against local `uv.lock` (nanobind, `raylib_nb`, Cython, pyzmq, ...; cached, <100ms when unchanged; offline-safe)
3. GPU/ION/DSP device permissions; display on DRM: Weston stopped (`NO_MASTER=1` comes from `launch_env.sh`)
4. F4 panda: Python library, pandad.py, SPI disabled (USB-only), native USB transport (with the unplug check) and health packet
5. Compiled comma three support: AR0231 camera sensor, Venus encoder wait, kernel UAPI headers, `tici` device type, the modem process

Details per section: `plugins/c3_compat/DESIGN.md`.

**venv_sync.py**:
- Parses `uv.lock` TOML, walks dependency graph, filters PEP 508 markers
- `--runtime-only` mode (boot default): runtime dependencies, the `comma-deps-*` wheels and `msgq-ipc`'s build extra
- Hash cache at `plugin_data_dir("c3_compat") / ".venv_synced_hash"`

---

## COD Integration

- **Port 80**: COD binds it directly; `setup_service.sh` grants the venv's Python `cap_net_bind_service` on every boot (no iptables redirect).
- **Plugin API**: plugind serves REST on `127.0.0.1:8083` — plugin list, enable/disable
- **Software panel**: CHECK → DOWNLOAD → INSTALL flow matching stock openpilot

---

## On-Device Validation

```bash
# Verify COD running
ssh comma@c3 "curl -s http://localhost/health"

# Verify the plugin API (plugind)
ssh comma@c3 "curl -s http://127.0.0.1:8083/v1/plugins"

# Verify plugins deployed
ssh comma@c3 "ls /data/plugins-runtime/"

# Verify config.py deployed
ssh comma@c3 "python3 -c 'import sys; sys.path.insert(0, \"/data/plugins-runtime\"); from config import PLUGINS_RUNTIME_DIR; print(PLUGINS_RUNTIME_DIR)'"

# Verify hook system
ssh comma@c3 "cd /data/openpilot && python3 -c \"
from openpilot.selfdrive.plugins.hooks import hooks
hooks._loaded = True  # skip plugin load
hooks.register('test', 'p1', lambda x: x * 2, 50)
assert hooks.run('test', 5) == 10
print('Hook system OK')
\""

# Check plugin logs
ssh comma@c3 "cat /tmp/plugin_logs/plugin_speedlimitd.log"
```
