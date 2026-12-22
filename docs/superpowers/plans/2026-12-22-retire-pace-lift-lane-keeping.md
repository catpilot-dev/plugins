# Retire Pace Lift and lane_keeping (Arc Smooth): spec + plan

Rev 3 (Director gate 1: REVISE, then APPROVE on rev 2; its suggestions folded in). Date 2026-12-22. User decisions (this session): "upstream AccelBoost works pretty well with Scarab model, Pace Lift can retire now,
as well as Arc Smooth"; scope = plugins **and** the catpilot hooks (`planner.accel_boost_enabled`, `planner.e2e_accel`); lane_keeping
deleted **entirely** (not kept as a pass-through).

## Goal
Remove the pace_lift plugin, the lane_keeping plugin (Arc reference + "Arc Smooth" toggle) and the two catpilot planner hooks that only
pace_lift used, with no change in driving behaviour versus today's C3 settings (PaceLiftEnabled=0, LaneKeepArcSmoothTest=0).

## Behaviour contract
- Longitudinal: upstream AccelBoost always applied to the e2e candidate (today: hook returns True / no subscriber -> same).
- Lateral: BMW Direct tracking runs on the raw `desired_curvature` from controlsd. Today with Arc Smooth OFF, lane_keeping returns the
  input `curvature` unchanged, so the controller input is bit-identical. Without the R10 gate removal, deleting lane_keeping would silently
  fall back to the **stock** lateral controller: the gate removal is the safety-critical part of this change.
- `controls.curvature_correction` call site in catpilot stays (generic hook, no subscriber).

## Out of scope
- connect-on-device: `lane_keeping` bus entry / dead green-ring / sort entry are harmless when the topic is absent (ring already dead:
  reads a `state` key lane_keeping never sends). Follow-up with the next COD release.
- Historical docs (docs/superpowers/{specs,plans}, docs/releases/2026.12.13, dated History sections) stay unchanged.
- drive_report lk_mode.py / lon_extract.py paceLift branch: kept for old routes.

## Tasks

### Task 1 (engineer) - catpilot planner hooks
Repo `/home/oxygen/catpilot-dev/catpilot`, branch `rebase/v1.0`.
- `openpilot/selfdrive/controls/lib/longitudinal_planner.py:132-145`: replace both hook blocks with upstream v1.0's line, verbatim:
  `output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)`. Delete `import math`. Keep `hook_allows`
  (used by `curve_speed_enabled`) and every other catpilot hunk (v_cruise hook, vTarget).
- Delete `controls/tests/test_e2e_accel_hook.py`. In `controls/tests/test_planner_boost_curve_hooks.py` delete `TestAccelBoostHook` and
  `test_other_hook_independent`. New observer: wrap `planner.accel_boost.update` on the instance, call through, and record the e2e input,
  the `curve_offset` argument and the return value. Keep every curve_speed assertion, and keep
  `test_disabled_curve_speed_lets_accel_boost_see_a_clear_road`: it becomes the only proof that the boost reaches the candidate, so make
  e2e the winning candidate (preset `planner.a_cruise` above the ask; otherwise the jerk-limited cruise candidate wins the min) and assert
  `planner.mpc.source` is e2e and `output_a_target` equals the recorded return value.
- `DESIGN.md:45,139-140` (patch summary, hook rows), `README.md:32` (Lane keeping row).
- Check c3_compat boot patches do not touch the edited planner lines (grep c3_compat patch list for longitudinal_planner).
Verify: `PYTHONPATH= uv run pytest openpilot/selfdrive/controls/tests -q` green; `git grep -n "e2e_accel\|accel_boost_enabled"` empty;
`git diff v1.0 -- openpilot/selfdrive/controls/lib/longitudinal_planner.py` shows no hunk on the `accel_boost.update` line and no `math` import.

### Task 2 (engineer) - plugins
Repo `/home/oxygen/catpilot-dev/plugins`, branch `rebase/v1.0`.
- `git rm -r plugins/pace_lift plugins/lane_keeping`.
- BMW `bmw/latcontroller.py`: delete `_LK_REGISTER_MODULE`, `_lane_keeping_ready()`, the gate at 171-177, R10 comment 124-134; fix docstring
  1-5 and comments 342-343, 416 ("raw model desired curvature"). `bmw/interface.py:102` comment.
  Tests: remove the lane_keeping stub from `mock_deps` and the 2 gate tests (972-989); **add** `test_direct_installs_without_lane_keeping`:
  with no `plugins.lane_keeping.register` in sys.modules, `on_lat_controller_init` patches `lac.update` (Direct installed, no warning).
- `ui_mod/driving_panel.py:152-162, 251-252` (Pace Lift row, `_on_pace_lift`); delete `ui_mod/tests/test_driving_panel_pace_lift.py`.
- `plugins/tests/test_load_smoke_v1_0.py`: EXPECTED without both; drop the Arc Smooth row and `accel_boost_enabled` asserts.
- `speedlimitd/tests/test_curve_speed_integration.py:3,48,61`: stop using `planner.e2e_accel` as observer; use the same
  `planner.accel_boost.update` wrapper as Task 1, all assertions kept.
- `install.sh`: delete the lane_keeping ENFORCE block (310-322), fix comment 247-248, source the new file and call it after `install_plugins`.
- New `install.d/retire_plugins.sh` (precedent: `install.d/mapd_migration.sh`): `retire_plugins` removes exactly
  `$PLUGINS_DEST/pace_lift` and `$PLUGINS_DEST/lane_keeping`, and echoes each. It refuses to run when `PLUGINS_DEST` is empty or `/`,
  no-ops when a dir is absent, and only prints under `DRY_RUN=true`. No generic prune: the runtime dir holds non-repo files.
- New `plugins/tests/test_retire_plugins.py` (sandbox under tmp_path as in `test_mapd_migration.py`; never runs or sources install.sh):
  both ids removed including `data/`, `.enforced` and `.disabled`; other plugin dirs, `config.py`, `.pids/` and a stray log untouched;
  second run is a no-op; dry run deletes nothing; empty or `/` `PLUGINS_DEST` deletes nothing and returns non-zero;
  a failed delete warns and returns 0 (install.sh runs under `set -euo pipefail` at every boot; the cereal step must still run).
- Docs: `bmw_e9x_e8x/LATERAL_CONTROLLER.md` current-law sections (7-16, 1209, 1248, 1283-1292, 1365-1366, 1398; History untouched),
  `README.md:17,42-44,55-56` (enforced example -> c3_compat), `bus_logger/README.md:7`, `docs/HOOK_INTEGRATION_POINTS.md:22,36-37,107`,
  `docs/VISION.md:70,142`, `docs/INTEGRATION_ARCHITECTURE.md:41,76`.
Order: the final suite run happens after Task 1 is committed in the sibling catpilot tree (the plugins tests import it).
Verify: `PYTHONPATH= uv run pytest -q` (full plugins suite) green; `bash -n install.sh`; `git grep -n "lane_keeping\|pace_lift\|PaceLift\|ArcSmooth\|Arc Smooth\|e2e_accel\|accel_boost_enabled"`
hits only: `install.d/retire_plugins.sh` and its call/test, `test_direct_installs_without_lane_keeping`, LATERAL_CONTROLLER History,
`docs/RELEASE_PROCESS.md:93`, `docs/HOOK_INTEGRATION_POINTS.md:133`, docs/superpowers, docs/releases.

### Task 3 (PM) - drive_report lane lines (extract.py, compare_model.py)
`data/drive_report/extract.py:29-30` reads `line_l/line_r` (and kref/kin) from the `lane_keeping` topic and defaults 0.0 -> after retirement
it would report 0.00 lane offsets silently. Read lane lines from modelV2 (`laneLines[1].y[0]`, `laneLines[2].y[0]`, probs) as
`rebase_v10/damping/high_eval/extract_5ba.py:46` does; kref/kin from `bmw_lat_control` `desired`/NaN. `compare_model.py:46-47` reads the same
topic and would silently drop every sample: same modelV2 source. Verify on route 5eb: offsets match the logged `lane_keeping` line_l/line_r at
matching times, and `report.py` runs end to end with NaN `kin`.

### Task 4 (PM) - deploy (only after user go, after Director gate 2)
0. Car offroad. Back up both runtime `data/` dirs on the device to `/data/retired_plugins_20261222/{pace_lift,lane_keeping}/` with `cp -a`,
   and confirm `LaneKeepArcSmoothTest` and `PaceLiftEnabled` are byte-exact `0` (one byte, `od -c`; checked 2026-12-22: they are).
1. Push both shas to `v10-incoming` on the C3. catpilot: `merge --ff-only v10-incoming` (boot-patched files); plugins: `reset --hard v10-incoming`,
   then `bash install.sh`. Reboot, re-seal rootfs ro.
2. Offroad checks: branch v10-test in both repos, DisableUpdates=1; both runtime dirs absent; plugind log free of load errors; c3_compat patch
   lines clean.
3. **Positive check before engaging** (user turns the ignition on, car stationary): `bmw_lat_control` is publishing. It sends every
   deviceMotion tick, engaged or not, and only when Direct is installed. No `hook 'controls.lat_controller_init' failed` in the log
   (`hooks.run` swallows an exception there, which leaves the stock controller in place silently). Not publishing = do not engage, roll back.
4. Next drive: `desired` in `bmw_lat_control` equals controlsd's desired curvature; no `lane_keeping` / `paceLift` topics.

Rollback (car offroad): push catpilot ca1cb1a421 and plugins 189f173 to `v10-incoming`, `reset --hard` both, `bash install.sh` (189f173 has both plugins and
no retire step, so the dirs return with an **empty** `data/`), then **restore the backed-up `data/` dirs before the reboot** and re-check the byte-exact `0`.
A missing file, or `0` plus a newline, reads as Arc Smooth ON.

## Gate 2 evidence
`git diff v1.0` of the planner file, both suite outputs (plugins run after Task 1 is committed), `test_retire_plugins.py` output, both grep results.

## Risks
- R10 gate left in or half-removed -> stock lateral controller (silent). Mitigation: new test + positive `bmw_lat_control` check before engaging.
- Rollback turns Arc Smooth ON. Mitigation: data/ backup and restore, byte check.
- `rm -rf` in a shipped installer. Mitigation: fixed id list, path guard, sandbox test.
- Stale runtime dirs keep loading (install.sh never prunes). Mitigation: retire step + on-device check.
- Curve-speed tests lose their observer -> coverage loss. Mitigation: rewrite, keep every assertion.
- Cost: engineer (Sonnet) x2, Director x2; no paid APIs; one reboot.
