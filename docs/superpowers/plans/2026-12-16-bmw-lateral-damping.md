# BMW lateral damping for Scarab — spec + plan

Date 2026-12-16. Owner: PM. Branch: plugins `rebase/v1.0` (the C3 runs 1.0). Lateral freeze
(2026-11-12) lifted by the user for this project only.

## 1. Why

User, after the first 1.0 drives on Scarab (Crumbly Cheddar weights) with Arc Smooth OFF: "Scarab
overshoots steering noticeably in mild curves, swinging the wheel back and forth." Evidence
(rebase_v10/t7_drive1/report.md §7, §7b; mild curves |κ| 5e-4..3e-3, 40–100 km/h):

| route | ref swing 0.2–2 Hz (1e-4) | band gain steer / IMU | DC ratio steer / IMU | lash |
|---|---|---|---|---|
| 5b8 (1.0, Scarab raw) | 1.11 | 1.34 / 1.23 | 0.89 / 0.77 | 5.9° |
| 5b6 (0.11.2, same model raw) | 0.97 | 1.18 / 1.00 | 0.92 / 0.79 | 6.0° |
| 054d (0.11.2, POP + Arc) | 0.43 | 1.27 / 1.12 | 0.83 / 1.13 | — |

The loop under-delivers steady curves (~0.8–0.9) and over-delivers the 2–5 s sway (1.2–1.35):
relative amplification ~1.5× at 0.2–0.5 Hz = an under-damped loop. Lash is not the driver (0 % of
worst 5b8 windows lash-dominated). Scarab's raw reference is the input that excites it; Arc (the
old excitation filter) costs centring on this model family (5b7, 549) and stays OFF.

## 2. Goal / scope

Goal: cut the loop's amplification of the slow reference sway on mild curves without losing steady
curve tracking, centring, lane-change behaviour or adding rattle.

In scope: the BMW lateral law (`plugins/bmw_e9x_e8x/bmw/latcontroller.py`), a closed-loop
offline simulator to size the change, a temporary on-car A/B switch, docs (LATERAL_CONTROLLER.md
History + constants), tests.

Out of scope: lane_keeping / Arc changes (reference conditioning), the model, servo hardware
(Loctite + shim is the user's separate fix), speedlimitd, stock openpilot. No HD-map/radar ideas
(vision-only constraint).

## 3. Approaches

| | approach | trade-off | verdict |
|---|---|---|---|
| A | **Rate (D) feedback on the measured response**: `P_nm − Kd·v²·d(δ_meas)/dt`, δ_meas = atan(κ_meas·L), κ_meas = yaw rate / v (already the controller's measurement), low-passed derivative; optional steering-wheel-rate variant (closer to the actuator, 0.044° quantum). | Adds damping where the overshoot is; keeps DC (D is zero in a steady curve). Risk: yaw-rate noise → torque chatter/rattle; resists genuine turn-in a little (lag at curve entry). | **Recommended** |
| B | Lower mild-curve P gain (`T_CAP_SCALE_BP[0]` 1.5 → ~1.1) and raise the feed-forward to hold DC. | Two known knobs, no new signal. But the 11-09 raise to 1.5 fixed gentle-bend under-steer; CF has a 0.2 m/s² deadband so the mildest bends lose DC; less gain = also less correction. | Fallback, sized in the same sim |
| C | Band-limit the reference (lane_keeping) at 0.2–0.5 Hz | Same class as Arc: removes the model's centring corrections. | Rejected |
| D | Shorter decision cadence (`CONTROL_HORIZON_S` 0.65 → ~0.4) to cut loop phase lag | Plausible extra phase margin, but cadence/ramp are coupled to lash take-up and rattle history. | Evaluate in sim only as a secondary knob |

## 4. Requirements (rev 2, after Director gate 1)

Frequency picture (Director cross-spectrum, controller desired -> measured, 12.8 s windows, 5b8/5b6):
gain 0.7 @ 0.1 Hz, 1.5 @ 0.31 Hz, 2.1-2.7 @ 0.55-0.7 Hz. The resonance sits at ~0.5-0.7 Hz.

R1. Switch off / Kd = 0 is **bit-identical** to today's law (differential replay,
`rebase_v10/t2/lateral_replay.py`).
R2. Absolute per-frequency gain (steer source), sim on 5b8 mild-curve windows: peak gain over
0.15-0.8 Hz reduced >= 30 % and <= 1.5; gain at 0.31 Hz <= 1.15. DC guard: gain at 0.1 Hz and the
held-curve DC ratio not lower than today -0.05. (No ratio target: a ratio can be met by raising DC.)
R3 (sim, inner loop only), vs today on 5b8 + 5b6 + 054d windows: kappa_meas-vs-kappa_ref tracking
error rms per band not worse below 0.15 Hz; torque 2-10 Hz rms (rattle proxy) <= +10 %; torque
reversals/min <= +10 %; take-ups/min and `tu_guarded` rate <= +10 %; no added t_cap binds; turn-in
lag (cross-correlation to kappa_ref on curve entries) <= +0.1 s.
R3-car (T6 only, the model reacts on the car): straight centre-offset sway, lane-change wrong-way
share and overshoot, steering press rate, lash. Threshold: ON arm not worse than the OFF arm beyond
the OFF arm's 95 % CI (bootstrap over windows/events).
R4. On-car switch: Driving-panel row "Lateral Damping" (BMW-only), file `data/LateralDamping` in
the plugin runtime dir, **absent file = OFF**, only '1' = on, read once per engagement — same
pattern as Arc Smooth. Not in plugin.json params. First deploy ships OFF; the user turns it on.
Telemetry adds `d_nm` (and the filtered rate) to `bmw_lat_control`.
R5. Constants documented in LATERAL_CONTROLLER.md (constants table + dated History + rollback).

## 5. Tasks (rev 2)

| # | task | worker | verification |
|---|---|---|---|
| T1 | **Closed-loop simulator** (`rebase_v10/damping/sim/`): plant fitted from logs - torque -> wheel angle (stiction: rack holds angle at zero torque, breakaway, lash 5.9 deg, CAN-tick ramp), wheel -> front wheel via the drive report's steer ratio, -> yaw/kappa via bicycle model + fitted lag/delay; controller = the REAL `latcontroller.py` (t2 harness import pattern), driven by each window's logged kappa_ref / v. Fit on 5b6 + 054d; 5b8 held out. | engineer | **Gate (both):** (a) current law reproduces 5b8 gain within +-20 % and phase within +-20 deg at each of 0.1, 0.2, 0.31, 0.45, 0.6, 0.8 Hz (Director's tf.py method), and DC ratio within +-0.05; (b) **known intervention**: sim predicts the 2026-11-09 straight-gain raise 1.25 -> 1.5 (routes 515-530 vs 532/534): torque reversals/min change in the car's direction and within half of the measured +20-28 %, and the per-frequency gain shift in the same direction as the logs. Gate (a) uses more windows than the Director's n = 15-18 estimate and only bins with coherence >= 0.6. One fix round; if either fails -> stop, PM reports to the user. |
| T2 | **Prototype in the sim** (controller patched in the sim only): A = rate feedback, primary source **wheel rate** (yaw lags the wheel ~0.3 s; simplest form = `kappa_pred` computed outside lane changes too), yaw-rate derivative as secondary; B = **P-only** lower mild-curve gain (`T_CAP_SCALE_BP[0]`; no feed-forward raise - 2026-11-08 do-not-revive); D = shorter `CONTROL_HORIZON_S`. Grid each; D keeps the torque rate within today's limit (STEP_MAX scales with the cadence). Pick the smallest change meeting R2 + R3; if none meets them -> stop and report, no threshold relaxing. | engineer, PM reruns the chosen point | R2/R3 table per candidate. |
| T3 | **Productionise the winner** in `latcontroller.py` behind constants + switch R4 + telemetry; unit tests (zero in steady state, sign opposes the measured rate, filter step response, absent file = off, '1' = on, read once per engagement); first drive at **half the sim-optimal change** (Kd, gain cut or cadence step alike); docs R5; local commit on `rebase/v1.0`. | engineer | Full plugins suite green (`PYTHONPATH= uv run pytest`); R1 bit-identical; PM reviews diff. |
| T4 | **Director gate 2** on sim evidence + diff. | PM -> director | APPROVE |
| T5 | Deploy to the C3 (plugins push to `v10-incoming`, `reset --hard`, `install.sh`) - **needs user go**. Ships OFF. | PM | Row visible; `d_nm` = 0 with OFF, live with ON. |
| T6 | Drive A/B: switch ON vs OFF arms, same roads where possible, possibly over 2-3 drives. **Minimum 180 mild-curve windows (6.4 s) per arm** (74/54 gave a CI width ~0.5; ~180 gives ~+-0.15). **Decision rule:** keep ON if the 0.3-0.7 Hz gain falls with a 95 % CI excluding 0, no R3/R3-car metric worse than its threshold, and the user's feel agrees; then a second step to the full sim Kd follows the same rule. | user drives, engineer analyses | report per arm. |

## 6. Risks and mitigations

- Rate-signal noise → rattle: wheel rate is quantised (0.044 deg), yaw derivative is noisy; low-pass
  (tau in the grid), R3 rattle/take-up metrics.
- Sim mismatch → wrong Kd: T1 validation gate on held-out 5b8; on-car switch for instant rollback.
- D resisting turn-in → late curve entry: R3 entry-lag metric; D on measurement only (not on the
  reference), so model jitter is not differentiated.
- Lash limit cycle: D adds no gain at the lash band edge in steady state; watch reversals/min.
- Safety: change is torque-only within existing t_cap/STEER_MAX/STEP_MAX/panda limits; no new
  actuation path.

Rollback: switch OFF on the Driving panel (default; takes effect at the next engagement), or `DAMP_KD = 0`.

Known limit (Director): the seg-0-type episodes are reference-driven (the swing is already in the
model output); damping is expected to remove roughly a quarter of the median felt swing, not all of it.

Cost: subagent tokens only (engineer for T1–T4, Director twice). No paid APIs, no outside posting.
No push to GitHub in this project; device deploy only with the user's go.


Director gate 1: REVISE (rev 1) -> APPROVE (rev 2) 2026-12-16; rev 2.1 folds in its three suggestions.

## Rev 3 (2026-12-16, user decision after T1 gate (a) FAIL)

T1: the sim matches DC, 0.1-0.3 Hz and the rattle/reversal/take-up statistics but not the 0.45-0.8 Hz
resonance (needs the model reacting to car sway - reference in the loop). User chose the **on-car
step**. Changes:
- T2 is reduced to a **safety sizing** in the sim, candidate A only (rate feedback on the measured
  steering-wheel motion, D on measurement): sweep its single knob, find the largest value that keeps
  every R3 sim metric within threshold and the DC ratio within -0.05 on 5b8 + 5b6 + 054d.
- R2 is judged **on the car only** (T6), with the same per-frequency method and decision rule.
- T3 ships **half of that largest safe value**, switch default OFF (unchanged).
- B and D are not prototyped now; they stay the fallback if the A/B shows no gain.

## Rev 3.1 (gate 2 APPROVE d168e8f, 2026-12-16)

- Selector (user request): Off / Low / Medium / High = 0 / 0.05 / 0.10 / 0.20 s (DAMP_TD_MAX 0.20 s = largest
  R3-safe value, turn-in lag binding), default Off, latched at engagement.
- T6 arm design: **Off vs Medium first** (>= 180 mild-curve windows each); High only after Medium passes the
  decision rule. Report tight-curve entries (High sits on the +0.10 s lag limit), press rate and the
  torque during presses.
- R3-car thresholds: ON arm not worse than the Off arm beyond the Off arm's 95 % CI (bootstrap) for
  straight centre-offset sway, LC wrong-way share/overshoot, press rate, lash, reversals/min.
- Follow-up before deploy: d_nm gated to 0 while steeringPressed (Director suggestion 2).
- Fallback B has on-car evidence: the 11-09 gain raise 1.25 -> 1.5 brought reversals +49 % (CI +26..+74 %).

## Rev 3.2 (2026-12-17, after 5ba)

5ba (Medium/Low/High, no Off arm): insufficient data at every level; High holds DC (1.02/0.98 vs 5b8 Off
0.94/0.86), no measurable 0.3-0.7 Hz reduction (+1 % [-25, +23]), R3 within Off CI except straight sway
and lash marginally above. User: "the steering wheel is steadier with High". **User decision:** daily
driving on High; the next test drive runs Off (whole drive) as the Off arm; arm design is now **Off vs
High** (Medium skipped). Same >= 180 mild-window minimum per arm and decision rule; include tight curves.
If High shows no 0.45-0.7 Hz reduction once both arms are full, next lever = decision cadence (candidate D)
in the sim.
