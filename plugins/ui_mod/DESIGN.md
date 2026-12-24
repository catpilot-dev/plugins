# UI Customizations — Design & Implementation

A `hook`-type plugin that decorates the openpilot UI process. It owns no
control logic: every hook runs inside the UI's own render/update loop and only
draws widgets, injects Settings panels, and reads status off the plugin bus.
All UI imports are lazy (inside the hook functions) — the plugin framework
loads `hooks.py` mid-import of the UI, so module-level UI imports would crash.

## Hooks

From `plugin.json`, all handlers in `hooks.py` unless noted:

| Hook | Function | What it does |
|---|---|---|
| `ui.settings_extend` | `on_settings_extend` | Registers two Settings panels: **Driving** (`DrivingLayout`) and **Plugins** (`PluginsLayout`), via `settings.add_panel`. Keeps the returned panel keys. |
| `ui.home_extend` | `on_home_extend` | Sets the home screen's left widget (`RouteMapWidget`) and right widget (`DriveStatsWidget`), and registers the eco/update-badge counter. |
| `ui.main_extend` | `on_main_extend` | Makes **Driving** the default Settings panel; wires the home "plugins" affordance to open the Plugins panel. |
| `ui.state_tick` | `on_state_tick` | Ticks the `DriveTracker` each UI frame; throttles target FPS (20 offroad, 60 onroad) on `started` transitions. |
| `ui.state_subscriptions` | `on_state_subscriptions` | Appends `pluginBusLog` to the UI's cereal subscriptions. Nothing on the live UI reads it; Connect-on-Device's headless replay renderer (`render_clip_headless.py`) does, to feed the overlays from an rlog. |
| `ui.render_overlay` (prio 40) | `on_render_overlay` | One callback per hook per plugin, so it runs both overlays: `brand_emblem.on_render_overlay` (white brand icon on a 30 % black circle, 192 px, top-right of the content rect at the old experimental-button spot: x = right - 30 - 192, y = top + 30; CarParams retried every 1 s until known, icon loaded once; plus the personality ring, below; priority 40 keeps it under c3_compat's SSD pill at 70, which shares the corner) and `road_info_overlay.on_render_overlay` (current road name / highway ref at the bottom of the onroad HUD). |
| `device.health_check` (prio 50) | `on_health_check` | Reports `{"ui_mod": {"status": "ok"}}`. |

## Panel-injection architecture

openpilot's Settings screen exposes `settings.add_panel(title, widget)`.
ui_mod calls it twice in `on_settings_extend` and holds onto the returned keys
so `on_main_extend` can set the default panel and open the Plugins panel on
demand. Each panel is a `Widget` that lazily builds a `Scroller` of list-view
items (`toggle_item`, `multiple_button_item`, `text_item`, `button_item`).

### Driving panel (`driving_panel.py`)

`DrivingLayout` rebuilds its scroller on every `show_event` (so newly
installed/removed plugins appear). The rows, in order:

1. **Personality** — `multiple_button_item`, writes the stock
   `LongitudinalPersonality` param; disabled when the car has no longitudinal
   control.
2. **Road Info**, **OSM Data Integration** — if
   `speedlimitd` present; toggle `speedlimitd`'s `OsmDataIntegration`, and ui_mod's own `RoadInfoOverlay`. The OSM toggle
   can add a conditional missing-tiles warning row directly under it — see
   below.
3. **Live Torque** / **Lateral Delay** — status text rows, only for
   torque-tuned brands in `torqued.ALLOWED_CARS`; poll `lateralTorqueParameters`
   / `lateralDelay` (10 s cache).
4. **Vehicle-specific rows** — appended by car plugins, see below.

A heading strip (brand icon + `CP.carFingerprint`) is drawn above the scroller
when a car is fingerprinted.

**Which logo** (`brand_logo.logo_name`, shared by this strip, the home emblem and the
onroad emblem): the first `_`-separated token of `CP.carFingerprint` with a `.png` in the
logo dir (`CHEVROLET_BOLT_EUV` -> chevrolet, `PSA_PEUGEOT_208` -> peugeot), else
`CP.brand`, else none. Makes without artwork (Cadillac, GMC, Buick, Holden) get no logo
rather than another make's.

**Missing-tiles warning.** When the OSM toggle is on, `_osm_tiles_missing()`
decides whether to insert an extra warning `ListItem` directly under it.
Precise signal first: speedlimitd's persisted `OsmTilesMissing` param
(`'1'`/`'0'`, written live by the daemon's OSM tile queries). If that param
has never been written (`''`), it falls back to a coarse offroad check —
walking `/data/media/0/osm/offline_hw` for
any file at all (the legacy pfeifer `offline/` dir no longer counts), treating an empty/missing tree as missing. The row (title
`⚠ Offline Map Tiles`, amber `TextAction` reading `Missing`) is only ever
built while the toggle is on; it never appears when the toggle is off,
regardless of tile state.

### Plugins panel (`plugins_panel.py`)

`PluginsLayout` scans `PLUGINS_RUNTIME_DIR` for `plugin.json` manifests and
renders one toggle per plugin (skipping `panel: false` and device-filtered
plugins; the device type is `HARDWARE.get_device_type()`, as in catpilot's
`check_compatibility`, and nothing is filtered if it cannot be read).
Enable/disable is a `.disabled` marker file in the plugin's runtime
dir; toggling one prompts a reboot (the plugin builder re-runs on next boot).
Plugins in `ESSENTIAL_PLUGINS` or carrying a `.enforced` marker render as
locked-on. A top **Plugin Updates** button runs `git fetch` / `rev-list`
against the plugins repo on the catpilot-aligned branch (background thread),
and on "UPDATE" does `git reset --hard` + `install.sh`, then offers a reboot.

## The `ui.vehicle_settings` dispatch pattern

ui_mod **owns the panel; car plugins contribute the rows.** Inside
`DrivingLayout._build_scroller`, once a car is fingerprinted
(`ui_state.CP is not None`), ui_mod dispatches:

```python
items = hooks.run('ui.vehicle_settings', items, CP)
```

Each car plugin registers a `ui.vehicle_settings` handler that appends its own
`toggle_item` / `multiple_button_item` widgets to `items` and returns the
list. The BMW plugin (`bmw_e9x_e8x`) adds its BMW-specific rows this way, and
speedlimitd its brand-independent "Curve Speed (speedlimitd)" toggle. This keeps car-specific UI in the
car plugin while ui_mod controls placement and styling, so the Driving panel
gains a vehicle section automatically for whatever car is detected, with no
ui_mod change. `hooks.py` registers the Driving and Plugins panels.

## Home screen widgets

- **`DriveStatsWidget`** (right column, `drive_stats.py`) — draws the brand
  emblem + model name, the **Last Drive** row, and the **Past 7 Days** row. The emblem is a plain logo
  (`logos/emblems/<name>.png`, name from `brand_logo.logo_name`, drawn at 260 px; no click handler, no params). openpilot 1.0 builds the home layout
  before `ui_state.CP` has been read (a params thread starts with the first UI frame), so the widget retries the
  CarParams lookup once a second from `_render` until it has the car; a car without a logo
  shows the model name only.
  Owns the shared `RouteMapRenderer` instance. Last-drive data is read from
  `.last_drive.json`, reloaded only when that file's mtime changes (i.e. after
  an offroad transition). A fourth cell, the drive's average fuel consumption
  (`9.1` / `L/100km`), comes from `.last_drive_fuel.json`, written by a car
  plugin: `{'version': 1, 'drives': [{'start_time', 'fuel_l'}, ...]}` (newest
  last). It is shown only when an entry's `start_time` is within 2 s of the
  drive's (both are stamped in the same `ui_state.update()`) and the drive is
  >= 1 km; otherwise the row keeps three cells. Any brand can write the file. Weekly stats are fetched from connect-on-device
  (COD): `GET http://localhost/v1.1/devices/{DongleId}/stats` on a background
  thread, retried until it succeeds.
- **`RouteMapWidget`** (left column, `route_map_widget.py`) — thin wrapper that
  renders the shared `RouteMapRenderer` if a trace is loaded, else a dark
  placeholder.
- **Eco/update badge** — `on_home_extend` registers a counter that sums
  `update_checker.get_update_status()`; the home screen shows a dot when > 0.

## Drive tracking (`drive_tracker.py`)

`DriveTracker` accumulates the drive stats live so nothing has to parse qlogs.
It registers an offroad-transition callback: **onroad → reset**, **offroad →
save**. It ticks from `ui.state_tick`, sampling only on `deviceState` updates
(~2 Hz, matching qlog resolution). Per tick it integrates `carState.vEgo` into
distance, adds wall time to duration, and — when `selfdriveState.enabled` —
into engaged distance/time (`dt` clamped to guard against process pauses). GPS
(`gpsLocationExternal`, valid-fix flag) fixes the start point, continuously
updates the end point, and appends to a trace with a 50 m minimum spacing; the
first fix's `unixTimestampMillis` is captured as `gps_time`.

On save it writes `.last_drive.json` atomically **only if** the drive was
≥ 5 s **and** ≥ 100 m (so ignition cycles don't overwrite a real drive); a
drive with no GPS lock inherits the previous drive's trace. It then
best-effort POSTs a brief summary to COD:
`POST http://localhost/v1/route/{route_id}/drive_stats` (route id resolved
from the newest realdata dir), fully guarded so no failure can escape `_save`.

## Personality ring (`brand_emblem.py`)

A 12 px ring on the edge of the onroad emblem's circle shows the driving personality, in
openpilot's own colours (read from its tables, so they follow upstream):

| Personality | Colour |
|---|---|
| Aggressive | background of a warning alert: `ALERT_COLORS[userPrompt]`, orange (0xDA6F25) |
| Standard | border while engaged: `BORDER_COLORS[ENGAGED]`, green (0x167F40) |
| Relaxed | border while disengaged: `BORDER_COLORS[DISENGAGED]`, dark blue (0x122839) |

It is read from `ui_state.sm['selfdriveState'].personality` every frame, so a change (the
BMW's long press of RESUME, the Driving panel) shows at once. It is drawn between the circle
and the icon, in the gap the icon already leaves, so neither moves. No ring when:

- openpilot does not control the speed: disengaged or BMW LKA mode (not `ui_state.engaged`, or
  `carState.cruiseState.enabled` false). Same test as the MAX box in speedlimitd, so the two
  come and go together, and a gas press keeps both;
- no `selfdriveState` has been received this drive
  (`ui_state.received_since_started`): the capnp default is `aggressive` and would flash
  yellow at each start. `sm.seen` stays true across drives and `sm.updated` flickers;
- the car has no openpilot longitudinal control (`ui_state.has_longitudinal_control`):
  the personality does nothing there;
- the value is unknown or anything raises: the emblem is drawn without it.

## Road info overlay (`road_info_overlay.py`)

`on_render_overlay` draws the current road bottom-center of the HUD: road
number, then name (`S20 外环高速`), or whichever of the two is known. It reads
`wayRef` / `roadName` from speedlimitd's `speedLimitState` topic over the
plugin bus, opening a `PluginSub` only when the
`/tmp/plugin_bus/speedLimitState` socket exists and dropping the sub when it
disappears. Gated by ui_mod's own `RoadInfoOverlay` param (on only for `1`, as the toggle shows it);
draws nothing when disabled or when the road has neither.

**Font.** The UI's fonts cannot draw road names: Inter is loaded with ASCII
only, and the Noto Sans CJK shipped with openpilot is a subset holding the 324
hanzi of the UI translations (it lacks 路). The AGNOS image carries the full
Noto Sans SC at `/usr/share/fonts/NotoSansSC-Regular.otf` (27,527 hanzi; all
11,209 Chinese road names in the 20 OSM tiles around Shanghai are covered), so
the whole label, road number included, is drawn in that font:

- `_label_font()` loads a font holding just the label's glyphs (`load_font_ex`
  with its codepoints, rasterized at 96 px, mipmapped) and keeps the six most
  recent labels. A new label costs 3-4 ms on the comma three, once.
- raylib sizes a font by line height, of which the em is 0.676 in Noto Sans SC
  and 0.826 in Inter; the label is drawn 1.2x larger so its glyphs have the
  size `FONT_SIZE` gives in the UI font.
- It is drawn with the unpatched `rl._orig_draw_text_ex`: gui_app's
  `draw_text_ex` swaps in its own (subset) fallback font when the UI language
  is Chinese.
- Fallback: where the system font is missing, cannot be loaded, or lacks a
  glyph of the label, Inter SemiBold draws what it can — the label if it is
  ASCII, else the road number alone, else nothing.
- Names longer than 16 characters are cut with an ellipsis.

## Route map rendering (`route_map.py`)

`RouteMapRenderer` draws a static map of the last drive from **OpenStreetMap
raster tiles, darkened** — the same source and look as COD's map. (CARTO's
dark basemap, used before, now returns an "API KEY REQUIRED" tile to keyless
requests. An offline vector basemap was
tried and reverted — polylines were impractical on the C3; `offline_basemap.py`
is gone, only stale `__pycache__`/test artifacts remain.)

Web-Mercator math (`_lat_lng_to_tile_xy`, `_tiles_for_rect`) picks the zoom
(clamped `MIN_ZOOM`..`MAX_ZOOM`) that fits the whole trace within
`FIT_PADDING` of the rect, centered on the trace bounding-box midpoint. Tiles
are 256 px from `tile.openstreetmap.org`, drawn at 2x (`TILE_PX` 512, bilinear)
so their labels are legible. A background thread downloads them sequentially,
darkens each with COD's `.map-tiles-dark` CSS filter (`darken()`: invert,
hue-rotate 180°, brightness 0.95, contrast 1.1, saturate 0.15, clamped per
step) and stores the result in `PLUGINS_RUNTIME_DIR/map_tiles/osm-dark/z/x/y.png`;
the main thread loads them as raylib textures. While any tile is missing the
pass repeats, after `RETRY_DELAYS_S` (10 s up to 5 min): the trace loads at
UI start, when the network is usually down and the clock still unsynced (so
TLS fails too). A newer trace or `cleanup()` bumps a generation counter that
ends the old thread. Following OSM's tile usage
policy, tiles are cached and reused: a cached tile is touched when used (never
back in time, so an unsynced clock at boot cannot age it into a prune), and
tiles unused for `TILE_MAX_AGE_DAYS` (30) are pruned, along with empty
directories (which also removes the old `cartodb/` cache). On top it draws
the trace polyline, green/red start/end markers, a small URL caption, and the
required "(c) OpenStreetMap contributors" credit, top-right (the UI font has
no "©").

## Plugin-bus topics & external endpoints consumed

| Source | Where | Used for |
|---|---|---|
| `speedLimitState` (plugin bus) | `road_info_overlay.py` | `wayRef` / `roadName` overlay |
| COD `GET /v1.1/devices/{id}/stats` | `drive_stats.py` | weekly stats |
| COD `POST /v1/route/{id}/drive_stats` | `drive_tracker.py` | push per-drive summary |

## Configuration / params

ui_mod's **own** param is a file in its data dir
(`PLUGINS_RUNTIME_DIR/ui_mod/data/`, read/written via `config.read_plugin_param`
/ `write_plugin_param`). The Driving panel also read/writes params belonging to
*other* plugins and a couple of stock openpilot params.

| Param | Owner / store | Meaning |
|---|---|---|
| `RoadInfoOverlay` | ui_mod data dir | Road-name overlay: on only for `1`, unset = off |
| `OsmDataIntegration` | speedlimitd data dir | OSM-as-base-speed toggle; ui_mod reads/writes it like any other cross-plugin toggle — the region-resolved default and freshness/priority logic live entirely in speedlimitd |
| `OsmTilesMissing` | speedlimitd data dir, **write-owned by speedlimitd** | Missing-offline-tiles flag consumed by `_osm_tiles_missing()` for the warning row; ui_mod only ever reads it, never writes it |
| `LongitudinalPersonality` | openpilot `Params` | Driving personality |

Plugin enable/disable in the Plugins panel is a `.disabled` marker file in each
plugin's runtime dir, not a param.

## Key files

```
ui_mod/
  plugin.json          # manifest — the hook table above
  hooks.py             # hook handlers (panels, home, tick, health)
  driving_panel.py     # DrivingLayout — Driving Settings panel + ui.vehicle_settings dispatch
  plugins_panel.py     # PluginsLayout — plugin enable/disable + updates
  brand_logo.py        # logo_name — which logo file a car gets
  drive_stats.py       # DriveStatsWidget — home right column, COD stats
  drive_tracker.py     # DriveTracker — live drive-stats accumulator + COD POST
  route_map.py         # RouteMapRenderer — darkened OSM tiles + GPS trace
  route_map_widget.py  # RouteMapWidget — home left column wrapper
  brand_emblem.py      # ui.render_overlay — brand icon in the top-right corner (old exp-button spot) + personality ring
  road_info_overlay.py # ui.render_overlay — road name/ref from speedlimitd
  tests/
```
