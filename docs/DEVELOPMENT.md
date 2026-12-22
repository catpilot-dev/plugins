# Plugin Development

Technical reference for working on this repo. For what the plugins do,
see the top-level [README](../README.md) and each plugin's own README.

## Directory Layout

```
plugins/
├── install.sh                     # Plugin installer (→ /data/plugins-runtime/)
├── install.d/                     # Helpers sourced by install.sh (migrations, pyzmq check)
├── infra/installer/               # install.catpilot.dev Worker
├── tools/                         # Maintainer tools (PC only)
├── .github/                       # Scheduled CI (upstream model watch, OSM tile build)
├── logos/                         # Brand emblems and icons for all supported cars
│   ├── emblems/                   #   Color SVG+PNG (512px)
│   └── icons/                     #   White-on-transparent PNG (168px)
├── plugins/                       # Plugin packages + shared modules (config.py, fonts.py)
└── docs/                          # Architecture and technical docs
```

## Installation mechanics

Plugins are installed automatically with catpilot. To update manually (the
checkout is on the branch that matches catpilot's; `install.sh` re-aligns it):

```bash
ssh comma
cd /data/plugins
git pull && bash install.sh
```

install.sh copies plugins to `/data/plugins-runtime/`, injects cereal
schemas and services, clears bytecode caches, and writes a restart marker.
The plugin daemon (plugind) detects the marker when offroad and restarts
managed processes and the UI.

### Enable/disable from SSH

```bash
# Disable a plugin
touch /data/plugins-runtime/speedlimitd/.disabled

# Re-enable
rm /data/plugins-runtime/speedlimitd/.disabled
```

Plugins with an `.enforced` marker are required by the platform: `install.sh`
writes it for `c3_compat` on a comma three, and the Plugins panel shows them
locked on.

## Writing a Plugin

A plugin needs a directory in `plugins/` with a `plugin.json` manifest and
one or more Python modules.

### Minimal example

```
my_plugin/
├── plugin.json
└── my_hook.py
```

**plugin.json:**
```json
{
  "id": "my_plugin",
  "name": "My Plugin",
  "version": "1.0.0",
  "type": "hook",
  "hooks": {
    "planner.v_cruise": {
      "module": "my_hook",
      "function": "on_v_cruise",
      "priority": 50
    }
  }
}
```

**my_hook.py:**
```python
def on_v_cruise(v_cruise, v_ego, sm):
    return min(v_cruise, 120.0)
```

### Plugin types

- **hook** — registers callbacks on catpilot hook points, runs in existing processes
- **process** — runs as a managed daemon via plugind (PID files in `/data/plugins-runtime/.pids/`)
- **car** — registers a car interface via monkey-patching (no opendbc fork needed)
- **hybrid** — combination of hook + process

### Key rules

- **ALL UI imports MUST be lazy** — import inside the hook function body,
  not at module level. Hooks load during `__init__` mid-import.
- **Plugin params** go in `/data/plugins-runtime/<id>/data/` (use
  `config.read_plugin_param` / `write_plugin_param`), never `/data/params/d/`
  (openpilot wipes unknown keys on boot). `/data/plugins/` is only the git
  checkout that install.sh copies from.
- **Fail-safe by default** — if a hook callback raises, that call returns the
  hook's default value and the remaining plugins on the hook are skipped. Catch
  what you can handle, so your plugin does not cancel the others.

### Available hooks

See [HOOK_INTEGRATION_POINTS.md](HOOK_INTEGRATION_POINTS.md) for the
authoritative list of the hook call sites with files and signatures.

## Testing

Run from the repo root. The repo has no `pyproject.toml`: use any Python 3.12+
environment that has `pytest`, `numpy`, `pillow`, `pycapnp` and `requests`.

```bash
PYTHONPATH= python -m pytest
```

That run uses stubs where openpilot is missing and skips the suites that need it. For the
full run against the catpilot tree (the real opendbc, planner, selfdrived and a headless
`raylib_nb`), use the catpilot checkout's interpreter next to this repo (it needs `pytest`
installed, `uv sync` removes it):

```bash
PYTHONPATH= ../catpilot/.venv/bin/python -m pytest plugins
```

Tests that require openpilot/opendbc auto-skip when those dependencies are
unavailable. Nothing runs the suite for you: the repo ships no git hook and CI
runs only the model watch's own tests, so run it before you push.
