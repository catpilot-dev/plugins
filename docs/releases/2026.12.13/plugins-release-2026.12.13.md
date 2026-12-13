# catpilot plugins 2026.12.13

Rolling update for the v0.11.2 channel. Install it from the Plugins panel on the
device (Update button), or from the COD update banner, which updates COD first
and then the plugins.

## Do this after updating

1. **Reboot the device.** Required. The plugin set changed (mapd removed, Pace
   Lift added) and the cereal schemas are rebuilt at the next boot. Until you
   reboot, parts of the old plugin set keep running.
2. **Update COD** (v0.11.2-2026.12.13) from the update banner on the COD web page.
   The panel's Update button updates plugins only, not COD.
3. **China only: download your map tiles** on COD's **Map Tiles** page. Speed
   limits from OpenStreetMap now need these tiles (see below).
4. **If you use Model Selector:** after the matching catpilot update the device
   runs the stock driving model. Activate your model again in Software and reboot.

If the COD banner offers only the COD update, update the plugins from the Plugins
panel instead.

## Important change: OSM speed limits are China-only

The mapd plugin is gone. speedlimitd now reads only catpilot's own offline map
tiles, which are built monthly **for China**. Outside China there are no
OpenStreetMap speed limits any more (the older downloaded map tiles are no longer
read). Inside China, download your area on COD's Map Tiles page; until you do,
speed limits from the map are missing there too. Nothing crashes either way.
Your mapd binary and any old tiles stay on the device, unused.

## What's new

- **Pace Lift (new, OFF by default).** In experimental mode, lifts the model's
  acceleration request toward the speed target when the model is slower than it.
  Strength follows Driving Personality (Aggressive strongest, Relaxed off). Turn
  it on under Driving. Needs the catpilot update that ships with this release.
- **C3 SSD health.** On a comma three, a dropped SSD now shows a red SSD icon
  (or a red banner when parked) and "Not recording" in grey when only a
  recording process stopped. Tap the red icon to reboot. A logging failure no
  longer blocks or ends engagement; if a process that drives the car is down,
  openpilot behaves as upstream. Needs the catpilot update for the engagement
  part; the icon works without it.
- **Road info** shows the road name, drawn larger; the BMW temperature block is
  larger too.
- **Route map** draws OpenStreetMap tiles (the previous basemap now needs an API key).
- **speedlimitd:** a faster lead overrides guessed limits as well; a curve cap
  above a guessed limit binds at once; the speed ceiling re-anchors to the car's
  speed when a floor releases; a right blinker before a lower guessed limit
  releases the road floor. The Map Curve Look-ahead toggle is removed.
- **Models:** the Model Selector downloads upstream models from Hugging Face.

## BMW E9x/E8x

- Re-engaging DCC with the speed stalk while in LKA mode no longer steps the MAX
  speed.
- Braking and acceleration with DCC: hard braking requests land in the deadzone,
  small braking requests keep DCC's hold offset, small acceleration requests
  fade in, sustained ones get the full lift after 2 s, plus5 is no longer sent,
  openpilot no longer cancels DCC at the minimum setpoint, a released DCC slot
  command is never resumed, and a stopped car shows 0 km/h.
- Slope Compensation is retired.
- **Lane keeping:** Model Centring (BMW-only toggle, off by default) adds the
  model's slow lane-centring correction to the Arc. The BMW-only Arc Smooth
  toggle (default on) stays for evaluating new driving models.

## Needs the matching catpilot update

Pace Lift and the C3 engagement fix use two hooks added to catpilot on the
v0.11.2 channel. catpilot updates itself and applies at the next reboot. Until it
does, those two features are present but inactive; nothing else is affected.

## Rolling back

Revert catpilot first, then plugins. See the [rollback runbook](https://github.com/catpilot-dev/plugins/blob/dev/docs/releases/2026.12.13/rollback-runbook.md).

Plugin versions bumped to 2026.12.13: bmw_e9x_e8x, c3_compat, lane_keeping,
model_selector, pace_lift, speedlimitd, ui_mod. Unchanged: bus_logger,
screen_capture.
