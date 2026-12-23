# catpilot plugins

Plugins for [catpilot](https://github.com/catpilot-dev/catpilot) — the
features that ride on top of stock openpilot. catpilot installs them by itself:
its first boot (with network) fetches the plugins branch that matches the
installed catpilot release.

## What you get

### On the road

| Plugin | What it does for you |
|--------|----------------------|
| `bmw_e9x_e8x` | Makes BMW E9x/E8x cars (E82/E90 family) drivable with catpilot: cruise control, steering, lane changes — no factory driver-assist needed |
| `speedlimitd` | Watches the speed limit for you — from offline OpenStreetMap data (optional toggle) and what the camera sees (lane count, road type) — and slows the car for sharp curves and highway ramps |

### On the screen

| Plugin | What it does for you |
|--------|----------------------|
| `ui_mod` | The catpilot look: home screen with drive stats and a route map, your car's emblem on the driving screen, and extra settings panels (Driving, Plugins) |
| `model_selector` | Lets you download and switch between driving models from the Software panel |
| `screen_capture` | Tap the camera icon to save a screenshot of the driving screen |

### Under the hood

| Plugin | What it does for you |
|--------|----------------------|
| `c3_compat` | Keeps the comma three fully supported on current catpilot (display, panda, OS compatibility) |
| `bus_logger` | Saves the plugins' status messages into the drive logs, so problems can be diagnosed after a drive |

## Turning things on and off

<img src="docs/plugins_panel.png" width="49%" alt="Settings → Plugins panel" /> <img src="docs/driving_panel.png" width="49%" alt="Settings → Driving panel" />

*(The Driving panel screenshot is from an older version; its rows have changed since.)*

- **Settings → Plugins** — one toggle per plugin.
- Feature-level switches live in their own panels: for example, the
  **Driving** panel has the BMW steering toggles, and the **Software**
  panel hosts the model selector.
- A few plugins are marked *enforced* because the device depends on them
  (for example `c3_compat` on a comma three) — those stay on.

## Updating

Plugins update separately from catpilot, and only when you ask. A small dot on
the home screen means an update is waiting; install it in **Settings → Plugins →
Plugin Updates** (tap CHECK, then UPDATE, then reboot) or from Connect-on-Device.
Updates stay on the release branch your catpilot is on.

## Learn more

Every plugin has its own `README.md` inside
[`plugins/`](plugins/) explaining what it does in more detail; the more
technical ones also carry design docs (for example
[`c3_compat/DESIGN.md`](plugins/c3_compat/DESIGN.md)).

Want to build a plugin or understand the framework? Start with
[`docs/DEVELOPMENT.md`](docs/DEVELOPMENT.md).

## License

MIT
