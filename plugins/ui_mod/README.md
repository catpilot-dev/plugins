# UI Customizations (ui_mod)

The catpilot look-and-feel: a branded home screen with your car emblem
and drive stats, and the extra Settings panels.

## What you see

### Home screen (offroad)

<img src="../../docs/catpilot_offroad.png" width="66%" alt="catpilot home screen: last-drive map, car emblem, drive statistics" />

- **Left**: a map of your **last drive** — the GPS trace on a dark map, a
  green dot where you started and a red dot where you stopped, auto-zoomed to
  fit the whole route.
- **Right**: your car's **emblem and model name**, your **last drive**
  (distance, time, % engaged) and a **past-7-days** summary (distance, hours,
  drives, % engaged). The weekly numbers come from the connect-on-device
  service; the last-drive numbers are measured on the car itself.
- A small **update dot** appears when plugin updates are available.

### Driving screen (onroad)

<img src="../../docs/bmw_e9x_onroad.jpg" width="66%" alt="Driving screen: road ref S20 at the bottom" />

- If enabled, the current **road name / highway ref** shows at the bottom of
  the screen (read from the speed-limit plugin).
- openpilot 1.0 removed the experimental-mode button (e2e is always on). Your
  car's emblem still shows on the home screen, and on the driving view it is
  back in the top-right corner where the button used to be, as a plain logo
  (white brand icon on a dark circle, not tappable).
- The **ring around the emblem** is your driving personality: orange for
  Aggressive, green for Standard, dark blue for Relaxed. It changes as soon as
  you switch. It shows only while openpilot controls the speed: no ring when
  disengaged or in LKA mode.

### Settings

ui_mod adds two panels to Settings:

- **Driving** — everything about how the car drives: personality
  (aggressive / standard / relaxed), plus Road Info and OSM Data Integration
  when the speed-limit plugin is installed. When a car is recognized, that car's **own settings**
  (e.g. BMW lane-change and steering options) appear in this same list, under
  the car's emblem and fingerprint.
- **Plugins** — turn whole plugins on and off, and check for / install plugin
  updates. Some core plugins are locked on and can't be toggled.

The Driving panel is the default panel Settings opens to.

<img src="../../docs/driving_panel.png" width="66%" alt="Settings → Driving panel: personality plus the plugin toggles" />

*(Screenshot from an older version: Cruise Speed Memory, Lane Keeping and the Mapd/OSM row are gone.)*

*The Driving panel on a recognized BMW — the car's emblem and fingerprint sit
above the toggles.*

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
