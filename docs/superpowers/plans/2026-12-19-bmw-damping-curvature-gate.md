# BMW Lateral Damping — curvature gate (spec + plan), rev 2

Date 2026-12-19. Status: Director gate 1 APPROVED (round 2, with the four edits below applied); user answers folded in. Repo: plugins `rebase/v1.0`,
`plugins/bmw_e9x_e8x/bmw/latcontroller.py`. Log analysis: `/home/oxygen/catpilot-dev/rebase_v10/damping/high_eval/` (rev 3
report, `hi_lib.py`, `tel/`). Offline sim: `.../damping/sim/` (safety check only). New work dir: `.../damping/gate/`.

## Why

User feel (2026-12-19): Off is more accurate on straights but swings the wheel back and forth more in turns; High is steadier in
curves, a bit worse on straights. Rev 3 logs agree: High/Off straight sway 1.23 [1.09, 1.39] (lane-line centre offset,
speed-matched), mild-curve reversals/km 0.45 [0.26, 0.75]. Director check of the rev 3 telemetry: High costs nothing on the
straightest windows (kappa_g < 0.25e-3: 5.10 vs 5.14 cm); the penalty sits at kappa_g 0.25–0.75e-3 (ratio 1.27–1.35), and the
benefit starts in the mild band (p10 0.5e-3, p50 1.0e-3). D/P is speed-independent (both ∝ v²), so the cause is curvature, not
speed. The two regions overlap: a gate is a trade-off.

**User decisions (2026-12-19):** (1) straight-line accuracy wins where the two overlap; (2) keep ungated High reachable through a
hidden data-file switch (no UI), for same-day gated-vs-ungated comparison.

## Goal / non-goals / anti-goals

- Goal: Off-level straight-line accuracy with damping on (any level > 0), keeping damping in moderate and tight curves.
- Accepted cost: part of High's gentle-curve (|κ| ~0.5–1e-3) benefit is given up.
- Non-goals: retuning DAMP_TD_MAX / DAMP_TAU_S, the P law, the feed-forward, the selector levels or the UI.
- Anti-goals: gate chatter; any change at level 0 (bit-identical); reviving retired experiments.

## Design

- Gate signal `kappa_g`: low-pass of `|desired|` with coefficient `DT_DEVICE_MOTION / (DAMP_GATE_TAU_S + DT_DEVICE_MOTION)`,
  `DAMP_GATE_TAU_S = 1.0`, updated on every deviceMotion tick while engaged, including presses, lane changes and below the fade
  band (the output there is already zeroed by the existing rules; the filter keeps tracking so it is current when they end).
  Seeded at the engagement edge with `abs(desired_curvature)` of that `update()` call (the edge runs before `state['desired']`
  is refreshed). Kept: LP(|·|) and |LP(·)| separate straight/mild equally (balanced accuracy 0.75–0.80, Director check), and
  LP(|·|) holds through S-bends.
- Gate `damp_gate = interp(kappa_g, DAMP_GATE_KAPPA, [0, 1])`, `d_nm *= damp_gate` (level > 0 and gate switch on).
- Breakpoints `DAMP_GATE_KAPPA = [k0, k1]` from Task 0. Straight priority: k0 at or above the top of the band where High's sway
  penalty is significant (expected ~0.75–1.0e-3); k1 = k0 + a width from the table (expected 1.5–2.0e-3). Candidate grid:
  (0.00075, 0.0015), (0.00075, 0.002), (0.001, 0.0015), (0.001, 0.002), extended by Task 0 if the table points elsewhere.
- Hidden switch `data/LateralDampingGate`: `'0'` = ungated (today's law), absent or anything else = gated. Latched at the
  engagement edge like the level. No UI.
- Telemetry (debug payload): `damp_gate` (0..1; 0.0 at level 0) and `damp_kappa_g` (1/m), plus `damp_gated` (bool, the latched
  switch). Update `test_payload_exact_key_set`, LATERAL_CONTROLLER.md §9, and the high_eval extractor's column list.
- After a lane change kappa_g is still high for ~1 s, so the gate stays open briefly on the following straight — accepted.

## Tasks

### Task 0 — log occupancy and per-bin effect table (analysis agent that wrote rev 1–3, log-only)
On the rev 3 arms (`high_eval/tel`, Off vs ungated High), compute `kappa_g` exactly as designed (seeded per engagement) and, in
bins of window-mean kappa_g (edges 0, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0e-3, ∞): straight sway (speed-matched within bin) ratio
High/Off and mild-curve reversals/km ratio, each with the cluster-bootstrap CI used in rev 3; occupancy (engaged minutes per bin per
arm); and for each candidate pair the mean gate in straight and in mild windows.
Selection rule (written down before looking at the result, PM applies it): k0 = lowest edge ≥ the upper edge of every bin
whose sway-ratio CI lies above 1 (bins with < 20 windows in either arm are skipped; Off has no straight windows above 1.0e-3);
if no bin shows a significant penalty, k0 = 0.00075 (default). k1 = k0 + 0.0005 (the steepest allowed ramp). The mean gate on
bins with a significant reversal benefit is reported as information only. Director dry run on rev 3: k0 = 0.75e-3 → (0.00075,
0.00125), mean gate on benefit bins 0.55. Speed matching within a bin falls back to speed as a regression covariate (rev 3 OLS)
when a bin has too few windows to match. Output `gate/out/occupancy.txt`, `gate/report.md` §0.

### Task 1 — safety check in the sim (engineer, offline)
For the chosen pair, run `size_damping.py`'s R3 / DC criteria (`size_damping.verdict()` against the level-0 baseline) on its
routes (5b8, 5b6, 054d, already extracted in `sim/tel2`) with the gate added by source patch (identical code to Task 2), at level 3.
Pass = verdict passes, as ungated TD 0.20 did. Fail → stop, PM reports. No sway or gain conclusions from the sim (it has no lane
position; its 0.31–0.6 Hz validation failed). Output `gate/out/safety.txt`.

### Task 2 — implement (engineer, plugins repo, test-first)
Constants `DAMP_GATE_KAPPA`, `DAMP_GATE_TAU_S`; state `damp_kappa_g`, `damp_gate`, `damp_gated`; hidden switch read like
`_damping_level()`; gate applied to `d_nm`; telemetry keys; comment block, LATERAL_CONTROLLER.md §9.
Tests (`tests/test_latcontroller.py` pattern): level 0 output bit-identical to before; switch `'0'` → bit-identical to today's
ungated High; |desired| held < k0 → `d_nm == 0` with a moving wheel; held > k1 → equals ungated; midpoint → half; a step in
|desired| → gate at 62.3 % of the step after 20 ticks (exact coefficient); engagement inside a curve starts at that curve's gate;
press / lane change still zero `d_nm`; `damp_gate == 0.0` at level 0; payload key set updated. Whole `bmw_e9x_e8x` suite passes.
Commit locally. Re-run Task 1 on the committed file: drop only the gate source patch, keep `FORCE_LEVEL3`, and assert the run is
live (d_nm rms > 0 and `damp_gate` strictly between 0 and 1 somewhere in the trace). `damp_gate` = 1.0 when the switch is '0' at
level > 0; `damp_kappa_g` is computed and logged at level 0 too (output stays bit-identical).

### Task 3 — on-car comparison (user's go to deploy; analysis agent for rev 4)
Only after Gate 2a. Deploy: push the commit to C3 `refs/heads/v10-incoming`, `git reset --hard`, `install.sh` (plugind applies
offroad), then verify the deployed commit in `/data/plugins-runtime` (align_branch gotcha). Rollback: selector Off, or
`echo 0 > /data/plugins-runtime/bmw_e9x_e8x/data/LateralDampingGate` (ungated; over ssh between trips, so ungated runs are separate
trips), or reset to the previous plugins commit.
Design: same-road alternation per engagement, Off ↔ gated High as the primary contrast, with some ungated High (switch `'0'`) on
the same roads for the gated-vs-ungated contrast. Volume target: ≥ 60 engaged minutes > 40 km/h over ≥ 2 days, ≈ 200 straight and
≈ 150 mild windows in the gated arm (the PM tracks the count after each drive).
Criteria (straight priority):
- Arms: ungated = rev 3 High + new switch-'0' engagements; Off = rev 3 Off + new alternated Off; gated = new. Same-road subset
  reported as a sensitivity row.
- Pass: gated/ungated straight-sway CI below 1 (expected ≈ 0.81, well powered) and gated/Off point estimate ≤ 1.10.
- Reported, not gating: mild-curve reversals gated/Off and gated/ungated (expected between Off and ungated), tight-curve user feel.
- Fail: gated/Off straight sway CI above 1.10 → back to the PM/user (keep ungated or Off; no further tuning without a new plan).
- Inconclusive (volume reached, bounds straddle) → user feel decides the daily setting; the data stays in the report.

### Gate 2a (Director, before deploy): diff, test output, Task 0 table, Task 1 safety on the committed file.
### Gate 2b (Director): Task 3 rev 4 result.

## Risks / cost

- Gentle-curve steadiness partly lost (accepted by the user).
- Straight/mild separation by kappa_g is imperfect (0.76–0.80 balanced accuracy): some straight windows keep partial damping.
- Data volume: ≈ 60 min engaged gated + comparable alternated Off + a few separate ungated trips, over ≥ 2 days of user driving
  (roughly 2–3 h of driving in all); offline compute local; one plugins deploy.
