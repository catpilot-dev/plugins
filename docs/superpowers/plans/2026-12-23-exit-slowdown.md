# Slowing down for exits and ramps (speedlimitd)

**Goal:** the car starts easing off when the driver signals for an exit and is at ramp speed before the ramp's first curve.
User, 2026-12-23: "We can also implement the slowing down for exit and ramps", then "ease off as soon as I signal, go ahead
with the plan". Building starts after Director gate 1 and the user's go; deploying needs its own go.

**Base:** plugins `rebase/v1.0` f27e781. speedlimitd only: no BMW controller, no catpilot, no Connect-on-Device.
**Study:** `rebase_v10/curve_limit/`: `exits.py`, `exit_rule.py` (the rule below, runnable), `exit_open.py`, `exit_sim.py`,
`exit_sens.py`, `exit_sens2.py`, `exit_firm.py`, `lane_rule.py`, `exit_hazard.py`, results in `out/`.
Routes 5cb, 5e7, 5e9, 5eb, 5ef, 5f0 (197 min).

## What is wrong today
- The ramp limit arrives a median 7.5 s after the signal (road-name guard, expressway hold, 3 s VISION hold), then MAX falls at
  0.5 m/s2 and the car follows about 3 s behind.
- The model sees a ramp curve late. 5f0 S20 exit: first cap 63 m before the curve at 80 km/h, braked at 2.0 m/s2. 5f0 金海路 exit:
  no curve in the model until after the driver braked.

## Change
1. **`osm_query.OsmTileReader.exit_context(lat, lon, bearing_deg) -> (ramps, way)`**, from the tile already in memory:
   - `ramps`: `[(ahead_m, side_m)]` for every `*_link` way whose first node is -40..400 m ahead along the heading and whose first
     segment is within 45 deg of it; sorted.
   - `way`: `(highway class, name or ref, distance_m)` of the nearest way with a segment within 30 deg of the heading, or None.
     `on_ramp` = class `*_link` and distance <= 15 m.
   - No tile, tile still loading, or any error: `([], None)`. Only a ramp's **start point, road class and name** are used, never
     its curve shape (map curves are unreliable here; user rule 2026-07-28).
2. **New `exit_slow.py`, class `ExitSlow`** (pure, clock passed in; reference: `exit_rule.py`). Output: exit MAX (0 = none) and
   descent rate. Both blinkers on (hazard lights) = no signal of either side.
   - **Step 1 by map:** exit-side blinker, v >= 50 km/h, no gas, not on a ramp, ramp start -25..300 m ahead within 10 m sideways.
     MAX 60, 0.5 m/s2 (today's comfort descent). Remembers the main road's name.
   - **Step 1 by camera (user's rule, 2026-12-23):** the published lane count falls from >= 3 to <= 2 within 7 s of the last
     exit-side blinker tick (about 5 s after a 2 s signal), v >= 50, no gas, published `osmHwType` not `motorway` (the camera
     undercounts lanes on expressways, route 534). MAX 60, 0.5 m/s2, until the lanes are back or 5 s; by then the normal road limit has
     followed (3 s hold).
   - **Step 2, on the ramp**, only from step 1 by map: `on_ramp` no more than 30 m before the ramp start. 0.8 m/s2, MAX 46 (= today's ramp MAX) with <= 2 lanes, else 60.
   - **Back from step 2:** two map queries in a row that match the main road by name -> step 1, or over when 60 m past the ramp
     start. **This does not depend on the lane count.** Also over: 20 s, or 3 s off the ramp with >= 3 lanes.
   - **Step 1 by map ends:** 60 m past the ramp start. **Gas ends step 1** until a new signal (a held blinker does not restart it); in step 2 it only suspends, as
     today. The other-side blinker ends everything. MAX is then the normal road MAX at once.
   - **Road limit falls within 10 s after an exit signal:** 0.8 instead of 0.5 m/s2, for 20 s or until the limit is above what it
     fell to.
     When the limit falls is not changed.
3. **Daemon.** `exit_context` runs with the 1 Hz tile query, GPS bearing from the same message; older than 2 s = no new start.
   Distance travelled integrates `carState.vEgo`. Exit side = the existing `_exit_blinker_is_left`. Active only when
   `country == 'cn'` (60 / 46 are Chinese ramp speeds) and in speedlimitd mode; a switch to manual resets it.
   `compute_max(mode, road_limit_kph, road_label, curve_cap_kph, set_kph, exit_max_kph=0)`: the exit MAX applies when it is below
   the road MAX, label **EXIT**; a lower curve cap still wins as CURVE. `safetyCapped` stays CURVE only.
   New published fields: `exitPhase` 0/1/2, `exitWhy`, `descent`. `roadLimit`, `speedLimit`, `safetyCap` are untouched.
4. **`planner_hook`.** The descent rate is `descent` from a fresh state, clamped to 0.5..0.8; missing or not finite = 0.5, and 0.5
   for stale state, no data and heartbeat loss. It replaces `CEIL_A_DOWN` in `_advance_ceiling` and `_guard_output`. It never
   exceeds `COMFORT_BRAKE` (0.8); the comment and DESIGN.md that say "always gentler" become "never steeper". EXIT is a hard
   limit: no lead override (already VISION only).
5. **Screen:** the MAX box shows 60, then 46, with the label EXIT. `ui_overlay` draws the label as it is; `cruise_hook` seeds MAX as
   today.

Not changed: curve caps, reactive cap, VISION hold and its guards, expressway hold. No new toggle.

## Expected (`exit_sim.py`: closed loop through the real planner_hook with change 4; 19 exits, 12 signals without an exit)
| | today | new |
|---|---|---|
| speed at the ramp's first curve (or 12 s after the signal), median | 59 km/h | 50 |
| hardest braking, median / worst | -0.88 / -2.00 | -0.78 / -1.41 m/s2 |
| peak a_y, median / max | 1.55 / 3.29 | 1.32 / 2.38 m/s2 |
| 5f0 S20 exit: speed at the curve, braking | 68, -1.67 | 50, -0.78 |
| 5f0 金海路 exit: speed at the curve, braking, a_y | 55, -1.79, 3.3 | 46, -1.03, 2.4 |

**How often** (`out/exit_open.txt`, 197 min): step 1 by map 19 times, 17 of them real exits or side roads
(21 and 18 in the replay of the built daemon, the reference);
step 1 by camera 22 times, 12 of them over in under 3.5 s because the lanes came back (some overlap with the map starts); firm
descent after a signalled limit drop 29 times, 18 at >= 50 km/h, 7 of those 18 undone within 8 s. MAX lowered 3.2 min in total.

**Cost when it is not an exit**
- **By map:** worst is 5ef +767 s, a lane change to the right 266 m before a ramp not taken: 89 -> 63 km/h over about 15 s at
  0.56 m/s2 on the expressway, 3.5 s lost. 5cb +1214 s (ramp 18 m ahead, briefly matched as the ramp): 80 -> 74.
- **By map, where the map takes the through road for a ramp:** 五洲大道 at X610 is matched as `trunk_link` for about 9 s. A signalled
  lane change up to 300 m before it gives a false step 2 of 8.8 s: MAX 60 at 0.8 m/s2 (84 -> 60), or 46 if the camera reads 2 lanes
  (84 -> 46). These are MAX targets, not simulated speeds.
- **Stress test** (`exit_inject.py`): a 3 s signal injected at each of 235 moments over 20 ramps the driver passed without
  signalling. False step 2 in 32, at most 8.8 s. Median loss of the MAX target per pass 18 km/h, worst 26; with lanes forced to 2: 19
  and 38.
- **By camera (gains little: 金海路 46 instead of 48 km/h and -1.03 instead of -1.22 at the curve):** up to 6 km/h for a moment, 0.5 s lost each (8 cases). Alone, the camera rule is right for about 14 of 30 signals
  (`lane_rule.py`), so it only eases.
- **Firmer descent after a signalled limit drop:** fires after any exit-side signal, also far from exits. Where the drop was undone
  within 8 s, braking is up to 0.76 instead of 0.56 m/s2 and the speed up to 4 km/h lower (`exit_firm.py`; 5cb +394 s goes 8
  lower but does leave for the side road).

**Variants** (`out/exit_sens_v2a.txt`, before the camera rule; `v2b` with it)
| | exits: worst braking / max a_y | worst speed lost without an exit |
|---|---|---|
| plan | -1.41 / 2.38 | 23 km/h |
| without the camera rule | -1.41 / 2.56 | 23 |
| step 2 and firm descent at 1.0 (no camera rule) | -1.41 / 2.30 | 23 |
| firm descent off (no camera rule) | -1.79 / 3.29 | 23 |
| main road MAX 70 (no camera rule) | -1.41 / 2.56, 54 km/h at the curve | 19 |
| range 200 m (no camera rule) | -2.00 / 2.58 | 0 |
| ramp starts 40 m later than mapped (no camera rule) | -1.41 / 2.56 | 20 |
| lane count always 2, with / without the main-road release (12 logged signals; see the stress test) | -1.41 / 2.56 | 23 / 35 |

Sideways limit 8-18 m and range 400 m: same exit figures; 12 m and more add one false start.

## Risks and limits
- The settings were chosen on the same six drives, on the user's usual roads. 5f0 is the only one not used for the curve change.
- The simulated car is 3 km/h slower at the curve than the logs (median; -14..+9, 21 approaches). It never presses the gas.
- Easing off starts on the main road, in front of following traffic: 0.5 m/s2 and not below 60 in step 1. **A
  false step 2 goes further**: 0.8 m/s2, and down to 46 when the camera reads 2 lanes (see the cost above). The user chose the
  start at the signal and says "normally when passing by exits, I will not blink". A lane change to the right within 300 m before
  a ramp is still taken for an exit; The user accepted the 89 -> 63 and 84 -> 60 cases,
  the firm descent after any exit-side signal and the camera rule on 2026-12-23 ("OK, let's build it.").
- A false step 2 on a main road without a name, or whose name changes there, ends only by the ramp match, lane count or 20 s.
- The camera rule can start again when the lanes flicker under a held blinker; 5 s is per start.
- A real ramp that the map match misses (5e7 +531 s) ends step 1 at 60 m; MAX goes up until the curve cap or the limit arrives.
- An exit that is neither signalled, nor on the map, nor narrowing is not slowed earlier than today.
- A map match that returns to the main road on a real ramp lifts MAX to the normal road MAX, as today (5e9 +1530 s).
- A ramp whose start lies in the next tile (0.25 deg grid) is not seen.

## Tasks
- [x] **1 Engineer, test first: `exit_context`.** Synthetic tiles: ramp ahead / behind / beside / opposite heading / 400 m limit; on a
  ramp parallel to the main road; no tile, loading, one-node way, NaN position or bearing -> `([], None)`.
- [x] **2 Engineer, test first: `ExitSlow`.** Every transition and limit in change 2 at its boundary. Named cases: one false ramp match
  on the main road with the lane count 2 throughout -> back within 2 map queries; hazard lights with a ramp ahead -> MAX never
  changes; gas in step 1 and in step 2; the firm rate ends when the road limit rises; blinker held, repeated, or on again on the
  ramp; a new signal after gas; other blinker; main road without a name; main road whose name changes after the ramp start; clock jumps; NaN speed; lane flicker 2/3/4; limit drop at 9.9 / 10.1 s.
- [x] **3 Engineer, test first: daemon, `compute_max`, `planner_hook`.** Real daemon publish feeding the real hook: EXIT 60 -> 46 with
  no output step below the car's speed and no slope above the published rate; CURVE below EXIT and back; gas; manual; stale
  state and heartbeat loss after 0.8 (descends at 0.5); other country; older daemon without `descent`; right-hand-drive side; the
  seeded set speed follows EXIT.
- [x] **4 Engineer, same commits:** DESIGN.md, README, `plugin.json` description if it no longer fits. Rationale in DESIGN.md, code
  comments one line.
- [x] **5a Engineer: replay** old (f27e781) and new daemon on the six routes with `replay_daemon.py` (add 5f0): outside
  `exitPhase > 0` only `descent` may differ; `roadLimit`, `speedLimit`, `safetyCap` identical everywhere; starts equal
  `out/exit_open.txt` (explain any difference).
- [x] **5b PM.** Full suites (plugins, catpilot venv). `exit_sim.py` with the built `ExitSlow` and hook: within 2 km/h and 0.1 m/s2 of
  the table; `exit_inject.py` with the built class: no false step 2 longer than 9 s. Render the MAX box with EXIT 60 and 46 for the user. `exit_context` on the laptop: < 2 ms per call.
- [ ] **6 Director gate 2, report, ask before deploy.** At deploy, before the install: time `exit_context` on the C3 from a temporary
  folder: median < 20 ms and p99 below twice that of the existing `query()`, else stop.

## Road check after deploy
At least 4 signalled exits under openpilot speed, one from the S20. Pass: at the first ramp curve <= 60 km/h (S20), hardest
braking <= 1.2 m/s2, no driver brake needed for the curve. Count signals without an exit that lowered MAX, and exits where
MAX went up again on the ramp. **Roll back** (plugins
f27e781, install.sh) if it slows for a ramp that is not on the driver's side, stays at 60 for more than 20 s or at 46 for more than 5 s on
the main road, or following traffic makes the easing uncomfortable.

## As built (branch `exit-slowdown`, 2026-12-23)
- `exit_sim.py` and `exit_inject.py` with the built `ExitSlow` and `planner_hook` give the prototype's output line for line.
- Replay of the real daemon (`out/replay_exit.txt`): all 19 map starts, plus 2 from the timing of the map query. **5e9 +1415 s is a third false
  start** (金海路, lane change to the right 290 m before a ramp): MAX 60 for 13.8 s, simulated 83 -> 60 km/h at 0.56 m/s2, 3.7 s lost.
  Camera starts: 16 of 22, plus 2; the differences are lane dips of about 2 s and gas.
- `safetyCapped` is false while EXIT is below the curve cap (126 of 59421 ticks); the curve cap still limits the output through `safetyCap`.
- `exit_context` takes 1.4 ms on the laptop (best of 5, p99 2.4), single calls up to 19 ms; the map query that already runs each second takes 4.9.
- `_guard_output` tolerates the ceiling's own slope: when the rate falls from 0.8 to 0.5, the slope stays above 0.5 for up to 0.6 s (jerk limit)
  instead of dipping to 0.33.
- Director gate 2 APPROVED 2026-12-23. First drive with Auto Lane Change off, so that the two features are judged separately.
