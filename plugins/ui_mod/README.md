# UI Customizations (ui_mod)

The catpilot look-and-feel: a branded home screen with your car emblem
and drive stats, and the extra Settings panels.

## What you see

### Home screen (offroad)

- **Left**: a map of your **last drive** — the GPS trace on a dark map, a
  green dot where you started and a red dot where you stopped, auto-zoomed to
  fit the whole route.
- **Right**: your car's **emblem and model name**, your **last drive**
  (distance, time, % engaged and, where the car plugin measures it, as on the
  BMW, fuel consumption) and a **past-7-days** summary (distance, hours,
  drives, % engaged). The weekly numbers come from the connect-on-device
  service; the last-drive numbers are measured on the car itself.
- A green **badge with a number** appears at the top when a plugin update is
  available; tap it to open the Plugins panel.

### Driving screen (onroad)

- If enabled, the current **road name / highway ref** shows at the bottom of
  the screen (read from the speed-limit plugin).
- Your car's emblem is in the top-right corner as a plain logo (white brand icon
  on a dark circle, not tappable).
- The **ring around the emblem** is your driving personality: orange for
  Aggressive, green for Standard, dark blue for Relaxed. It changes as soon as
  you switch. It shows only while openpilot controls the speed: no ring when
  disengaged or in LKA mode.

### Settings

ui_mod adds two panels to Settings:

- **Driving** — everything about how the car drives: personality
  (aggressive / standard / relaxed), plus Road Info, OSM Data Integration and
  Curve Speed when the speed-limit plugin is installed. Cars tuned with
  openpilot's live torque learner also show Live Torque and Lateral Delay. When a car is recognized, that car's **own settings**
  (e.g. BMW lane-change and steering options) appear in this same list, under
  the car's emblem and fingerprint.
- **Plugins** — turn whole plugins on and off, and check for / install plugin
  updates. Some core plugins are locked on and can't be toggled.

The Driving panel is the default panel Settings opens to.

## Supported devices

ui_mod only loads on the **comma 3 (`tici`) and comma 3X (`tizi`)** — the
manifest's `device_filter` excludes other devices. On a comma 4 (`mici`) the
plugin is skipped entirely and you get the stock UI. This is a testing
limitation, not a technical one: we have no comma 4 hardware to verify the UI
on. Once one is available, support is enabled by adding `"mici"` to
`device_filter` in `plugin.json`.

## How it's on/off

ui_mod is a normal plugin: **Settings → Plugins → "UI Customizations"**. With
it off you get the stock openpilot UI. There is no separate toggle for the
home screen or the emblem — they come and go with the plugin as a whole. The
individual features it exposes (Road Info, etc.) each have their
own toggle in the Driving panel.

## More

Architecture, the panel-injection and vehicle-settings dispatch pattern,
plugin-bus topics, and the route-map rendering are in
[DESIGN.md](DESIGN.md).
