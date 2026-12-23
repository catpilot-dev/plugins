# Slowing down for exits and ramps (speedlimitd)

**Goal:** the car starts easing off when the driver signals for an exit and is at ramp speed before the ramp's first curve.
User, 2026-12-23: "We can also implement the slowing down for exit and ramps", then "ease off as soon as I signal, go ahead
with the plan". Building starts after Director gate 1 and the user's go; deploying needs its own go.

**Base:** plugins `rebase/v1.0` f27e781. speedlimitd only: no BMW controller, no catpilot, no Connect-on-Device.
**Study:** `rebase_v10/curve_limit/`: `exits.py`, `exit_rule.py` (the rule below, runnable), `exit_open.py`, `exit_sim.py`,
`exit_sens.py`, `exit_firm.py`, results in `out/exit_*.txt`. Routes 5cb, 5e7, 5e9, 5eb, 5ef, 5f0 (197 min).

## What is wrong today
- The ramp limit arrives a median 7.5 s after the signal (road-name guard, expressway hold, 3 s VISION hold), then MAX falls at
  0.5 m/s2 and the car follows about 3 s behind.
- The model sees a ramp curve late. 5f0 S20 exit: first cap 63 m before the curve at 80 km/h, braked at 2.0 m/s2. 5f0 金海路 exit:
  no curve in the model until after the driver braked.

## Change
1. **`osm_query.OsmTileReader.exit_context(lat, lon, bearing_deg) -> (ramps, on_ramp)`**, from the tile already in memory:
   - `ramps`: `[(ahead_m, side_m)]` for every `*_link` way whose first node is -40..400 m ahead along the heading and whose first
     segment is within 45 deg of it; sorted.
   - `on_ramp`: the nearest way whose segment is within 30 deg of the heading is a `*_link` and at most 15 m away.
   - No tile, tile still loading, or any error: `([], False)`. Only a ramp's **start point and road class** are used, never its
     curve shape (map curves are unreliable here; user rule 2026-07-28).
2. **New `exit_slow.py`, class `ExitSlow`** (pure, clock passed in):
   `update(now, v_kph, signal, other_signal, ramps, on_ramp, lanes, pos_m, road_limit_kph) -> (exit_max_kph, descent_ms2)`
   - **Phase 1 (signalled):** exit-side blinker on, v >= 50 km/h, not already on a ramp, and a ramp start -25..300 m ahead within
     10 m sideways. MAX 60, descent 0.5 m/s2 (today's comfort descent).
   - **Phase 2 (on the ramp):** from phase 1, `on_ramp` and no more than 30 m before the ramp start. Descent 1.0 m/s2.
     MAX 46 (= today's ramp MAX, 40 + 15 %) with <= 2 lanes, else 60.
   - **Ends:** other-side blinker; phase 1: 60 m past the ramp start without being on it; phase 2: 20 s, or 3 s off the ramp with
     >= 3 lanes. MAX is the normal road MAX again at once.
   - **Ramps the map does not have:** when the normal road limit falls within 10 s after an exit signal, the descent is 1.0 m/s2 for
     20 s instead of 0.5, or until the road limit rises again. When the limit falls is not changed.
3. **Daemon.** `exit_context` runs with the 1 Hz tile query, GPS bearing from the same message; older than 2 s = no new activation.
   `pos_m` integrates `carState.vEgo`. Exit side = the existing `_exit_blinker_is_left`. Active only when `country == 'cn'` (the
   60 / 46 values are Chinese ramp speeds) and in speedlimitd mode; a switch to manual resets it.
   `compute_max(mode, road_limit_kph, road_label, curve_cap_kph, set_kph, exit_max_kph=0)`: the exit MAX applies when it is below
   the road MAX, label **EXIT**; a lower curve cap still wins as CURVE. `safetyCapped` stays CURVE only.
   New published fields: `exitPhase` 0/1/2, `descent`. `roadLimit`, `speedLimit`, `safetyCap` are untouched.
4. **`planner_hook`.** The descent rate is `descent` from the state, clamped to 0.5..1.0; missing or not finite = 0.5. It replaces
   `CEIL_A_DOWN` in `_advance_ceiling` and `_guard_output`. EXIT is a hard limit: no lead override (already VISION only).
   Gas suspends it as today.
5. **Screen:** the MAX box shows 60, then 46, with the label EXIT. `ui_overlay` draws the label as it is; `cruise_hook` seeds MAX as
   today.

Not changed: curve caps, reactive cap, VISION hold and its guards, expressway hold. No new toggle.

## Expected (closed loop through the real planner_hook with the change in 4, 18 exits and 4 signals without an exit)
| | today | new |
|---|---|---|
| speed at the ramp's first curve (or 12 s after the signal), median | 59 km/h | 51 |
| hardest braking, median / worst | -0.97 / -2.00 | -0.90 / -1.41 m/s2 |
| peak a_y, median / max | 1.42 / 3.29 | 1.13 / 2.30 m/s2 |
| 5f0 S20 exit: speed at the curve, braking | 68, -1.67 | 47, -0.95 |
| 5f0 金海路 exit: speed at the curve, braking, a_y | 55, -1.79, 3.3 | 45, -0.98, 2.3 |

- **Activations:** 18 in 197 min, 16 real exits. MAX lowered by the exit rule 2.9 min in total.
- **Cost when wrong:** worst is 5ef +767 s, a lane change to the right just before an exit: 89 -> 63 km/h at 0.56 m/s2 on the
  expressway, 3.5 s lost. A wrong limit drop after a signal goes up to 6 km/h lower than today (`exit_firm.py`, 6 cases).
- **Sensitivity** (`out/exit_sens.txt`): same exit figures with side 8-18 m, range 300-400 m, ramp starts 40 m later than mapped.
  Range 200 m: worst braking back to -2.00. Step 2 at 0.5 m/s2: worst a_y back to 3.29.

## Risks and limits
- The settings were chosen on the same six drives, on the user's usual roads. 5f0 is the only one not used for the curve change.
- The simulated car is 3 km/h slower at the curve than the logs (median; -14..+9, 16 approaches).
- Easing off starts on the main road, in front of following traffic: at most 0.5 m/s2 and never below 60 there (user's choice).
- An exit without a signal, or with the ramp missing from the map, is not slowed earlier than today.
- A ramp whose start lies in the next tile (0.25 deg grid) is not seen.

## Tasks
- [ ] **1 Engineer, test first: `exit_context`.** Synthetic tiles: ramp ahead / behind / beside / opposite heading / 400 m limit; on a
  ramp parallel to the main road; no tile, loading, one-node way, NaN position or bearing -> `([], False)`.
- [ ] **2 Engineer, test first: `ExitSlow`.** Every transition and limit in change 2 at its boundary; blinker held or repeated;
  re-signal on the ramp; other blinker; clock jumps; NaN speed; lane count flicker 2/3/4 on the ramp; limit drop at 9.9 / 10.1 s.
- [ ] **3 Engineer, test first: daemon, `compute_max`, `planner_hook`.** Real daemon publish feeding the real hook: EXIT 60 -> 46 with
  no output step below the car's speed and no slope above the published rate; CURVE below EXIT and back; gas; manual; stale
  state; heartbeat loss; other country; older daemon without `descent`; right-hand-drive side; the seeded set speed follows EXIT.
- [ ] **4 Engineer, same commits:** DESIGN.md, README, `plugin.json` description if it no longer fits. Rationale in DESIGN.md, code
  comments one line.
- [ ] **5a Engineer: replay** old (f27e781) and new daemon on the six routes with `replay_daemon.py` (add 5f0): outside
  `exitPhase > 0` only `descent` may differ; `roadLimit`, `speedLimit`, `safetyCap` identical everywhere; activations equal
  `out/exit_open.txt` (18; explain any difference).
- [ ] **5b PM.** Full suites (plugins, catpilot venv). `exit_sim.py` with the built `ExitSlow` and hook: within 2 km/h and 0.1 m/s2 of
  the table. Render the MAX box with EXIT 60 and 46 for the user. Time `exit_context` on the C3 while parked: < 20 ms per call.
- [ ] **6 Director gate 2, report, ask before deploy.**

## Road check after deploy
At least 4 signalled exits under openpilot speed, one from the S20. Pass: at the first ramp curve <= 60 km/h (S20), hardest
braking <= 1.2 m/s2, no driver brake needed for the curve. Count signals without an exit that lowered MAX. **Roll back** (plugins
f27e781, install.sh) if it slows for a ramp that is not on the driver's side, stays at 60 or 46 for more than 10 s on the main
road, or following traffic makes the easing uncomfortable.
