# BMW E9x / E8x

Unofficial support of openpilot on BMW E8x and E9x platforms.

Built on the community port by **dzid** and the
[BMW-E8x-E9x openpilot project](https://github.com/BMW-E8x-E9x/openpilot/wiki),
which worked out the StepperServoCAN steering actuator and the cruise-stalk
emulation this plugin drives.

<img src="../../docs/bmw_e9x_onroad.jpg" width="49%" alt="Driving an E90 with the BMW emblem on the driving screen (older screenshot)" /> <img src="../../docs/driving_panel.png" width="49%" alt="Settings → Driving with the BMW emblem and detected model (older screenshot)" />

*Older screenshots. The block at the bottom right of the driving screen now
shows coolant temperature and fuel consumption, and some of the rows in the
Driving panel picture no longer exist.*

## Hardware retrofit

The car needs CAN bus wiring and an external steering actuator based on
StepperServoCAN. Please read the
[project wiki](https://github.com/BMW-E8x-E9x/openpilot/wiki) for details.

## Improvements

**Curvature-based lateral control.** The stock torque control is replaced by a
controller that works in curvature, computing the torque needed to move the
wheels by the remaining curvature error. The result is far steadier tracking on
the hydraulic rack and StepperServoCAN actuator.
[LATERAL_CONTROLLER.md](LATERAL_CONTROLLER.md) is the full design.

**Fine-tuned DCC cruise control.** Longitudinal control on a DCC car works by
emulating cruise-stalk presses. The plugin owns the stalk message properly and
shapes set-speed changes to openpilot's target, so slowing for lead cars and
curves is smooth rather than steppy.

**Steering-only (LKA) mode.** Braking, a cancel press or DCC dropping out
(below 30 km/h) no longer switches openpilot off: steering stays engaged while
you drive the pedals, shown by a green LKA badge and a grey border. A second
cancel press switches openpilot off; set or resume brings cruise back. Below
30 km/h, where DCC can't engage, a tap of the cruise stalk up or down engages
steering only. Cars without the steering actuator skip this mode and disengage
as stock.

**VIN-based fingerprinting.** The plugin reads the model code straight from the
VIN, so model detection is deterministic. The cruise type and the steering
actuator are detected from the messages on the CAN bus.

## Supported cars

| Platform | Cars it covers |
|---|---|
| BMW E8x | 1-Series coupe / convertible (E82 / E88), 2004–13 |
| BMW E9x | 3-Series sedan / wagon / coupe / convertible (E90 / E91 / E92 / E93), 2005–11 |

## Settings

**Settings → Plugins → "BMW E9x/E8x Car Interface"** is the master switch.
With it on, BMW is a recognized car and openpilot fingerprints the vehicle at
startup; with it off, BMW isn't in the system at all.

When a BMW is detected, the vehicle section of **Settings → Driving** adds:

- **Auto Lane Change** — off by default. When on, a lane change starts by itself
  after three blinks (about 2 seconds after you push the stalk) at 50 km/h or
  more, without the steering-wheel button. **The car does not check the next
  lane: look before you signal.** Every signal at that speed counts, also one
  for an exit. To cancel before it starts, push the stalk the other way or
  brake; once it has started, only steering against it stops it. It starts at
  most once per signal. It does not start with the hazard lights on, when
  steering control came on after the blinker, or within 3 seconds of a signal to
  the other side or of the hazard lights. The button works as before in all
  these cases and below 50 km/h. A car coded to three flashes per flick may stop
  signalling before the start; hold the stalk or code it to five.
- **Engine Data Overlay** — coolant temperature (colored blue through red from
  cold to critical) and instantaneous fuel consumption in L/100km at the bottom
  right of the driving screen. On by default. With the ignition off, the Home
  screen's **Last Drive** row also shows that drive's average consumption.
- **Fault Code Scan** — off by default. When on, the engine, fuel pump,
  transmission and stability-control computers (DME, EKP, EGS, DSC) are asked
  for their stored fault codes each time you switch the ignition on. If none
  has a code (or the scan could not run: car moving, a diagnostic tester
  attached, no answer) nothing is shown. If at least one has a code, a **red**
  service icon appears at the bottom right of the driving screen, left of the
  temperature readout; **yellow** means an erase is queued. With the car
  stopped, tap the icon to open the **Vehicle service** page: the codes per
  module (BMW code numbers and the raw status byte, no text), when the scan
  ran, and two buttons. **Ignore** goes back and remembers nothing. **Clear**
  (red icon, car stopped) asks for confirmation (clearing also resets emission
  readiness and may reset learned adaptations) and queues the erase for the
  **next ignition-on**: switch the ignition off and on again (if the engine
  computer refuses, switch the ignition on without starting the engine, START
  without the brake). The page closes itself when you drive off or after 10
  seconds. If there are more codes than fit on the page, only the modules shown
  completely can be cleared. A queued clear cannot be cancelled; a code that comes back after it
  is a persistent fault that needs real service. Switching the toggle off also
  drops a queued clear. Body, MOST and gateway modules cannot be read from the
  C3: use a BMW diagnostic tool for those.
- **K-CAN on CAN2** — off by default, **only with K-CAN wired to CAN2 on a
  harness without a CAN2 relay bridge**: a harness box with relay pins 3/7
  lifted and R7 removed, or a direct USB-C breakout (no relay, CAN0/1/2 wired
  straight through). Runs CAN2 at 100 kbit/s instead of 500 so the car's body
  CAN (K-CAN) can be connected without disturbing it. Turning it on asks for
  confirmation; it takes effect after a reboot. Never turn it on with an
  unmodified harness box: there CAN2 is bridged to the engine CAN and this
  disturbs it. Before swapping the box or using another car, turn it off (or
  delete `/data/params/d/CanSpeedBus2Kbps` and reboot). If settings are reset
  while K-CAN is connected, turn it on again. The row is hidden if the installed
  openpilot is too old to have the setting.
- **Lateral Damping** — Off (the default), Low, Medium or High. Damps the
  steering swing in mild curves by resisting the wheel's own motion. It works in
  curves only: on straights it stays off at every level. A new setting takes
  effect the next time you engage.
- **Resume Button Repurposed** (information only, not a switch) — On this car the
  cruise stalk's resume button does double duty. A short press resumes cruise
  when cruise is off. While cruise is on, it switches the
  [speedlimitd](../speedlimitd/README.md) plugin between following the road's
  speed limit and manual mode, and does nothing without that plugin. A long
  press cycles the driving Personality.

Cruise set speed (no switch). These two decide the set speed when speedlimitd is
off or has no limit to offer, and Cruise Speed Memory also when speedlimitd is
in manual mode. In speedlimitd's default mode the set speed follows the road's
limit as soon as you engage, which replaces both:

- **Cruise Speed Memory** — re-engaging cruise within a drive restores the
  set-speed ceiling you last dialed in, instead of resetting to openpilot's
  default (your current speed, at least 40 km/h).
- **100 km/h initial set speed** — the first engagement of a drive starts the
  ceiling at 100 km/h, or your current speed if higher.

## Status and limits

This is a community port of an unsupported car. Treat it accordingly.

- **DCC is the tested cruise path.** Normal cruise control (NCC) is supported
  but much less exercised.
- **Factory ACC cars are not supported.** The ACC-module variants are
  recognised, but openpilot cannot engage on them.
- **The steering actuator must be on CAN1.** One wired to CAN2 is detected but
  not driven.
- **Tuned on an E90.** The E82 shares the software but has seen far less road
  time.
- **No cruise below 30 km/h**, per the car; steering-only mode covers it
  (see above).
- **openpilot 0.11.2 and later, including 1.0, need the updated panda
  firmware.** A panda flashed for 0.11.1 doesn't enter BMW safety there and
  nothing engages. Flash the dual-ordinal image first
  ([DESIGN.md](DESIGN.md), Panda safety).

## More

Architecture, the DCC cruise-stalk machinery, fingerprinting, hooks, params
and telemetry are in [DESIGN.md](DESIGN.md). The lateral controller has its
own deep-dive in [LATERAL_CONTROLLER.md](LATERAL_CONTROLLER.md).
