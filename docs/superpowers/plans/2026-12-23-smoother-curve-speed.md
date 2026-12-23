# Smoother, earlier curve slowing (speedlimitd)

**Goal:** speedlimitd slows for curves earlier and without steps, and holds tight ramps less slowly. User request
2026-12-23; the user said "go ahead after the Director approves" for building. Deploy needs a separate go.

**Base:** plugins `rebase/v1.0` after the small-fixes batch is merged. speedlimitd only: no BMW controller, no catpilot.
Connect-on-Device: only the Curve Comfort tile's label for the default (done, 4e4f525; deploy together).

## What is wrong today (routes 5cb, 5e7, 5e9, 5eb, 5ef; `rebase_v10/curve_limit/`)
- **Steps.** The enforced cap is snapped to 30/40/50/60/80, and a cap near the limit also drops the comfort offset at once
  (69 -> 60). On the BMW the cap becomes vTarget and so the DCC setpoint, which bypasses the planner's -0.5 m/s2 floor: a cap
  of 60 at 81 km/h brakes at up to 2 m/s2. When a curve is held for long, the release ladder lifts the cap by up to 20 km/h
  and drops it again (69 times in 5 routes).
- **Late.** The model under-reads curvature ahead: predicted/measured peak 0.88 at 1 s, 0.84 at 2 s, 0.76 at 3 s, 0.66 at 4 s
  (median, about 32 real curves, R < 167 m). The car's own delay (about 0.9 s) is not in the braking distance either.
- **Not the cause:** the 100 m look-ahead and the confidence cut-off (extending or loosening them changed nothing).
- **Tight ramps:** cap 30 at R 50 m; the driver pressed gas and drove 37-45 km/h.

## Change
1. **`curvature_speed_cap(model_msg, max_lat_accel, kappa_meas, v_ego=0.0)`**
   - `kc_i = k_i * interp(t_i, [0, 1, 2, 3, 4], [1, 1.12, 1.19, 1.32, 1.5])`, t_i = T_IDXS[i]. The 0.003 gate uses the raw `k_i`;
     target, hairpin derate and `v_curve` use `kc_i`. The measured apex point uses the measured curvature, uncompensated.
   - Braking distance `max(d_i - 1.0 s * v_ego, 0)`. v_ego = `carState.vEgo`; not finite or negative = 0. COMFORT_BRAKE stays 0.8.
   - Target a_y `interp(k, [0.008, 0.015], [T, min(T + 0.2, 3.0)])`, then the derate as today. T = `MapdCurveTargetLatAccel`, default
     1.5 -> 1.8 (the C3 holds `0` = default). Rounding, floor 30 and "0 at >= 100" unchanged.
2. **Release.** The 3 s hold stays. The ladder is replaced by a rise of 5 km/h per s (its average rate), dt clamped to 0.5 s,
   never above the current raw cap if there is one; off above 80 when there is none.
3. **MAX with a curve.** `compute_max` loses its `safety_capped` argument: the offset always applies to the road limit, and
   the curve cap wins, as CURVE, when it is below road limit + offset (or, in manual mode, below the set speed).
   `safetyCap` = the lowest safety-class candidate, rounded half up to 1 km/h, **not snapped**. So `maxKph` is the exact cap,
   and the hook, the seeded set speed and the screen all use that one number. `safetyCapped` = the label is CURVE.
   `speedLimit` and `curvatureCap` (sign display, telemetry) stay snapped.
4. **`planner_hook` is not changed.** It already assigns a CURVE MAX directly and bounds everything by `safetyCap`.
5. Unchanged: reactive cap (2.5 m/s2), CurveSpeedEnabled and its hook, gas suspend, lead-override protection.

**On screen:** during a curve the MAX box counts down in 1 km/h steps (69, 67, 65 ...) instead of 60 / 50 / 40. This differs
from what the user was told first; the user confirmed it on 2026-12-23 ("yes, MAX box counting down in 1km/h steps during
curves"). The number can move up by 1 and back, and VISION / CURVE can alternate when the cap sits at the road MAX.

## Expected (`sim4.py`, `sim5.py`: 12 logged approaches through the real planner_hook and the daemon's publish rules)
| | today | new |
|---|---|---|
| largest one-tick output drop under a smooth cap, limits 40/50/60/80 | 10-20 km/h | 1 km/h |
| peak a_y p50 / p90 / max | 2.04 / 2.22 / 2.83 | 1.95 / 2.22 / 2.43 |
| hardest braking p50 / p10 | -0.97 / -1.64 | -0.61 / -1.44 |
| lowest speed R > 80 m / R <= 80 m | 44 / 34 km/h | 46 / 38 km/h |
| largest cap lift undone within 1 s | 20 km/h | 1 km/h |
| on the 12 approaches: largest one-tick drop below the car's speed, median / max (`drops.py`) | 10 / 20 km/h | 3.0 / 8.5 km/h |
| ... drops above 5 km/h | 20 | 1 |

The model itself moves the cap by 2-5 km/h between updates, so real curves are not perfectly smooth.

Holds with the compensation at 0.6x-1.4x. Table fitted without one route and tested on it (`loro.py`): corrected median
0.86-1.13 on the three routes with 6+ curves per point, 0.76-0.89 on 5eb (3-4 curves); 5ef has one curve.

**Targets:** 1.8/2.0 was shown to the user on 2026-12-23 with its numbers, and the user said go. 1.5/2.0 would give a peak
of 1.79 / 2.20 / 2.43 and slightly harder braking (median -0.71), at the same lowest speeds.

## Tasks
- [x] **1 Engineer, test first: change 1 and 2.** Tests: compensation at each knot and past 4 s; gate on raw, target on compensated;
  measured point uncompensated; delay term with v_ego 0, 20, NaN, inf, negative, missing carState; target at k 0.005, 0.008,
  0.0115, 0.015, 0.02, 0.035; param 0 -> 1.8, clamp [1.0, 3.0]; hold, ramp rate, ramp bounded by a looser raw cap, re-latch,
  off above 80, toggle OFF drops at once.
- [x] **2 Engineer, test first: change 3.** Tests build the state with the real daemon publish code and feed the real hook, set
  speed seeded at `maxKph`, heartbeat present and absent: for limits 40/50/60/80, car at MAX, cap falling 0.6 km/h per
  update, no one-tick output drop above 1.0 km/h; limit 60: cap 69 -> no CURVE, 68 -> CURVE 68; manual, set 60, cap 57 ->
  CURVE 57; no road limit -> CURVE; reactive cap alone and as the minimum; lead override bounded by the cap; the guard never
  holds above the cap; NaN/inf caps never published.
- [x] **3 Engineer, same commits:** DESIGN.md (curve caps, MAX rule, field and param tables), comments, README if it names a target.
- [x] **4a Engineer: replay harness** `rebase_v10/curve_limit/replay_daemon.py`: the real old (`base_64ab554/`) and new
  `SpeedLimitMiddleware.update()` driven by the rlogs of the 172 segments (modelV2, carState, deviceMotion, GPS, deviceState at
  their logged times, 5 Hz), one process per route, about a minute. Output: per-tick `roadLimit`, `maxKph`, `maxLabel`,
  `safetyCap`; a summary of every `roadLimit` difference longer than 2 s, and minutes capped on straight road. `curvature_cap > 0`
  also shortens the lane-count demotion window (`curving`): if it causes a difference over 2 s, decouple the two.
- [x] **4b PM.** Full suites. Closed loop with the real functions: within 0.1 m/s2 of the table. Caps on straight road at most
  today's 0.05 min + 0.05. Reads the 4a output.
- [x] **5 Director gate 2, report, stop before deploy.**

## Road check after deploy
At least 5 curves under openpilot speed, one of them a tight ramp. Pass: peak a_y median <= 2.2 and none above 2.9; hardest
braking median <= 0.9 m/s2; median over the curves of the largest one-tick output drop <= 5 km/h (late-seen curves and reactive
cap engagements listed separately). **Roll back** if a curve needs the
driver's brake, a_y passes 3.0, or the car slows by more than 10 km/h on a straight road with CURVE showing.

## Known limits
- At the default target the cap never exceeds about 88 km/h (80 at 1.5, 93 at 2.0), so above that speed the first cap still
  appears as a step. The logs hold 15 min above 85 km/h (max 97) and no such cap; expressway driving is the untested case.
- One 86 km/h exit still brakes at 2 m/s2: the model sees that curve too late.
- The compensation is fitted on Scarab and on real curves only; another model may need another table.
- The simulated car is a simple DCC model: lowest speeds within 6 km/h of the logs, peak a_y up to 0.6 low.
- Rollback: the plugins commit before this one; no stored state changes.
