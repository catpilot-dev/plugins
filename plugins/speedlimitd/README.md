# Speed Limit Daemon

Works out the allowed maximum speed for the road you are on, shows it in the
MAX box, and slows the car for sharp curves and highway ramps.

## What it does

speedlimitd keeps a running estimate of the speed limit on the road you're on
and, in speedlimitd mode (the default at the start of every drive), sets
openpilot's cruise speed from it: the car speeds up as well as slows down. It
shows the resulting speed on the driving screen in the MAX box, with the source
named underneath.

It works out the limit from what it can see and what it knows about the road:

- **The map.** Pre-downloaded offline map tiles tell it the road's identity —
  its name, and whether it's a numbered expressway (a "G" national or "S"
  provincial route). On expressways it raises the limit accordingly (120 km/h
  for G, 100 for S; 80 for S routes with a four-digit number), and holds it while the map still places you on the expressway,
  even if the camera briefly sees fewer lanes (a truck hiding the lane lines,
  a merge). It drops to the ramp limit once the map agrees you've left. By default it does **not** trust the map's posted speed numbers or
  road geometry for ordinary roads — in China those are too often wrong or
  ambiguous where roads stack on top of each other — so it reads the road
  itself with the camera instead. An optional toggle (see below) lets it use
  the map's posted numbers directly, where they're reliable.
- **The camera.** It counts how many lanes the road has from the driving model
  and turns that into a sensible limit: a wide multi-lane road gets a higher
  limit than a narrow two-lane street.
- **Ramps (China).** Where the map shows you on a motorway or trunk-road ramp, MAX is at least 60 where the
  camera's lane count would give 46. A one-lane ramp stays at 35, and curves still slow the car. It lasts
  about 10 seconds past the ramp, and ends at once on an ordinary road. Ramps are often signed 40 or lower;
  watch the signs.
- **Curves.** It looks ahead at how sharp the road bends and works out a
  comfortable speed for the curve, then starts easing the cap down *before* you
  reach it so the slowdown is gradual, not a last-second lurch. A second,
  faster safeguard reacts to how hard the car is actually cornering and tightens
  the cap if a curve turns out sharper than it looked.

- **Exits (China).** When you signal towards the exit side at 50 km/h or more and a ramp starts within 300 m, or the
  road narrows to two lanes, MAX eases to 60 and the car starts slowing on the main road. On the ramp it stays
  at 60, or lower where the ramp's own limit is lower. If you do not take the exit, MAX returns to the road's limit shortly
  after the ramp, or at once when you signal the other way or, before the ramp, press the gas. A lane change towards the exit side just
  before a ramp looks the same and slows the car too. Hazard lights are ignored.

The road limit comes from one source: the map's posted number if you allow it,
else the expressway rule, else the camera's lane count. An exit or a curve can
only lower MAX from there.

## What it will and won't do

- **In speedlimitd mode the car drives up to MAX.** MAX is the road's limit plus
  a small comfort margin (15 % below 80 km/h, 10 % from 80), 60 on a ramp (see above), or a curve limit when
  a bend is the lower number. openpilot's set speed follows it, so the car speeds
  up when MAX rises as well as slowing when it falls. This needs openpilot to
  control the gas and brakes and to keep its own set speed, as on the BMW
  E8x/E9x. On a car that keeps its own cruise set speed, the plugin can only lower
  the speed, and + / − does not switch to manual. On a car whose own ACC controls
  the speed, MAX is display only: nothing slows the car.
- **How fast it reacts.** A map (OSM) limit takes effect at once. A limit the
  camera has guessed (VISION) only changes MAX after it has stayed steady for
  3 seconds, so a passing misread does not make the car jump. On a road the map knows by name, a
  guessed *drop* is also ignored while the road name has not changed (a lane-count misread at a junction
  or on faded markings), for at most 15 seconds. A new road name, an unnamed road or the exit-side blinker
  (right in left-hand-drive traffic, left in right-hand-drive; from 3 seconds before the drop) ends that
  wait, leaving only the normal 3 seconds. Rises wait 3 seconds too. When MAX drops,
  the car eases down gently (about 0.5 m/s², 0.8 on an exit ramp or after an exit signal) rather than braking hard. Curve
  limits are shown as MAX with the **CURVE** label in both modes; on the way into a curve
  the number counts down in steps of 1 km/h.
- **A faster car ahead.** With an OSM (map) limit, at an exit or in manual mode, MAX is a hard
  limit. With a VISION (guessed) limit, if the car ahead is clearly faster, the
  guess is probably too low, so your car may follow it above MAX, never faster
  than that car's last speed and never above a curve or safety limit.
- **The gas pedal always wins.** Press the accelerator and enforcement is
  suspended for as long as you're on the pedal. When you lift off, the car eases
  back down to MAX smoothly instead of dropping to it in one step. A curve limit
  applies again at once.
- When it's slowing the car, the deceleration is shaped to be comfortable — it
  leans on the same smooth braking the car already uses for cruise.

## Turning it on and off

Enable or disable the whole plugin from **Settings → Plugins**.

Two things you control while driving:

- **Switch between speedlimitd and manual.** Tap the MAX box on the driving
  screen, or, on the BMW E8x/E9x, press RESUME briefly while cruise is engaged. In *speedlimitd* mode, MAX is the allowed
  maximum speed for the road and openpilot's set speed follows it. In *manual*
  mode the set speed is yours alone (only a curve slow-down can still cap it) and
  the label reads **MANUAL**. Pressing + or − on the steering-wheel
  stalk switches to manual. Every switch to manual (tap, RESUME or stalk) starts at your
  current speed, rounded to the display unit; a stalk press then steps from it (at
  90 km/h one press gives 91). The mode you pick stays until you change it again — even if
  speedlimitd restarts during the drive; a new drive starts in speedlimitd mode in China and in manual mode
  elsewhere (see [Where it works](#where-it-works)). Whenever the car is not controlling
  your speed — cruise off, disengaged, or BMW LKA mode where you control the speed
  yourself — the MAX box shows the usual "–", with no label, and tapping it does
  nothing, and RESUME (BMW) is a plain resume there, so the mode cannot be switched; the mode you chose is remembered.
- **Who slows the car for curves.** openpilot 1.0 has its own curve slow-down
  (*CurveSpeed*). *Curve Speed (speedlimitd)* in the Driving panel picks which
  one is in charge. On (the default): this plugin's curve caps slow the car and
  openpilot's is switched off, so there is one set of curve behaviour to tune.
  Off: only openpilot's CurveSpeed slows for curves. If this plugin is off or
  not running, openpilot's CurveSpeed is always on.

### Where the limit came from

The small white label under the MAX box names where the number came from:

- **OSM** — a posted speed limit read from OpenStreetMap map data.
- **VISION** — worked out by speedlimitd itself, from the lane count the camera
  sees or from the map saying you are on a G/S expressway. This is the normal
  label on ordinary roads, and on ramps where MAX is 60.
- **EXIT** — you signalled for an exit, or are on its ramp: 60.
- **CURVE** — a curve or cornering safety cap is lower than MAX would otherwise be.
- **MANUAL** — you are in manual mode; the number is your own set speed.

## Using OSM speed limits

*OSM Data Integration*, in **Settings → Driving**, lets speedlimitd take
the posted limit straight from the offline map instead of inferring one from
lane count and road type. The curve and cornering caps still apply on top. The
posted limit replaces the camera's guess, even when the guess is lower.

- **Default: off in China, on elsewhere** — set once, at the first GPS fix.
  After that it's yours to change and it stays where you put it. "China" is a
  rectangle on the map that also covers Korea, Taiwan, western Japan, northern
  Vietnam and much of India; the plugin treats those as China too.
- **In China it's used only on G/S expressways**, where the map data has been
  verified; everywhere else on Chinese roads the camera decides.
- **Needs offline map tiles** for your area, downloaded through
  Connect-on-Device. Only tiles for China are published. If they're missing, the toggle shows a yellow warning and
  speedlimitd simply keeps reading the road with the camera — as it does
  whenever the map has nothing fresh and plausible to offer.

## Limitations

- **It's an assist.** In speedlimitd mode it also makes the car speed up to MAX.
  You are still driving and still responsible for the speed you travel at.
- **No high-definition map.** It has no lane-level HD map and no radar/lidar
  road model. Everything comes from the offline map tiles speedlimitd reads
  itself, plus the camera.
- **The camera can be fooled.** When it reads low, the gas pedal overrides it.
  It can also read high, for example beside a parallel road.

### Where it works

It's tuned and tested in **Shanghai, China** only. **Outside China every drive
starts in manual mode**, and we recommend you stay in it. Without a posted limit from the map, the plugin
applies the Chinese lane-count speeds everywhere (30, 40, 60 or 80 km/h), so on a
motorway MAX can be much too low, and in a town it can be too high.

- *OSM Data Integration* would give the right limits and is already on by default
  outside China, but it has nothing to read there: map tiles are published for
  China only. With tiles you build yourself (`tools/generate_hw_tiles.py`), it
  works on roads that carry a speed limit in OpenStreetMap; the others still get
  the speeds above.
- Tapping the MAX box still turns speedlimitd mode on, for that drive. Curve
  slow-downs apply in manual mode too.
- The plugin remembers the country of the last drive. On the very first drive, or
  the first after you leave China, it starts in speedlimitd mode and switches to
  manual, at your current speed, when GPS has its first position. "China" is a
  rough box on the map here too, see above.
- To switch it off for good, disable the plugin in **Settings → Plugins**.

## More

The source-fusion logic, exact thresholds, the curve and cornering caps, the
lane-count rules, telemetry, and every tuning parameter are in
[DESIGN.md](DESIGN.md).
