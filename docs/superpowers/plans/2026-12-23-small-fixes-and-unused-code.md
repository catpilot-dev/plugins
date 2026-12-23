# Small fixes and unused-code removal (plugins)

**Goal:** fix six small bugs found in the 2026-12-22 audit, add a personality ring to the onroad emblem (A6) and remove
code nothing uses. The user asked to
prepare this batch, not deploy it (2026-12-23).

**Base:** plugins `rebase/v1.0` 7400359. Local commits only. No push, no deploy, no C3 changes.

**Hard limit:** nothing here may change how the car drives. Not touched: `bmw/latcontroller.py`, `bmw/takeup.py`,
`bmw/carcontroller.py`, `lka_mode.py`, `safety/`, any DBC, catpilot. `speedlimitd.py` is touched only in F1/F2,
with an equivalence proof.

**Rules:** test first; UI imports stay lazy; docs updated in the same commit; no Co-Authored-By lines; code comments
one-liners. Tests: `PYTHONPATH= uv run pytest -q -p no:cacheprovider` (today 2092 passed, 32 skipped).

## Engineer A - UI and health (ui_mod, bus_logger, bmw register)

**A1 Road Info toggle.** Unset param: toggle shows ON (`driving_panel.py`, `!= '0'`), overlay is off
(`road_info_overlay._is_enabled`). Make both mean ON only for `'1'`. Unset = off in both. The C3 has `1`: unchanged there.
Tests: toggle and overlay agree for absent, `''`, `0`, `1`.

**A2 bus_logger health.** The process is `only_onroad`, but `on_health_check` warns whenever it is not running. plugind
passes `sm` (with `deviceState`). Warn only when `sm.seen['deviceState']` and `deviceState.started`; otherwise status
`ok`, with `process_alive` still reported. No `sm`, or not seen: not a warning (plugind itself starts nothing then).
Tests: offroad dead = ok; onroad dead = warning; onroad alive = ok; no `sm` = ok; unseen = ok.

**A3 Brand emblem.** Three places load `<CP.brand>.png` (`brand_emblem.py`, `driving_panel.py`, `drive_stats.py`). `gm`
and `psa` have no file. New lazy-safe helper `ui_mod/brand_logo.py`: `logo_name(CP, logo_dir) -> str | None`: the first
`_`-separated token of `carFingerprint`, lower-cased, that has a `.png` in `logo_dir` (first MATCH, not only the first token: PSA_PEUGEOT_208 needs its second); else `CP.brand` if it has one;
else None. All three use it. Effect: CHEVROLET_* gets chevrolet, PSA_PEUGEOT_208 peugeot; Kia, Acura, Audi, Jeep and Ram
cars get their own logo instead of the parent brand's. Cadillac, GMC, Buick, Holden still get none (no artwork; a wrong
badge is worse). BMW_E90 unchanged. Test: table of real fingerprints, plus every platform in opendbc resolves without
raising (skip if opendbc is absent).

**A4 Plugins panel device filter.** `plugins_panel.py` uses `'tici' if exists('/TICI') else 'unknown'`, so a 3X or four
is misidentified. Use `HARDWARE.get_device_type()` (as catpilot's `check_compatibility`), lazy import, evaluated in the
scan; if it raises, show the plugin (do not hide). Remove `IS_C3` if then unused. Tests: tici sees c3_compat and ui_mod;
tizi sees ui_mod, not c3_compat; mici sees neither; raising = all shown.

**A5 Cruise Speed Memory.** Remove the fixed, disabled ON row from `driving_panel.py` (user, 2026-12-23: it "can go now").
No replacement switch. The BMW feature itself is unchanged: `CruiseCeilingMemory` stays default on, read at each
engagement, no UI. Update ui_mod DESIGN; BMW README/DESIGN only where they mention the row.

**A6 Personality ring (new, user request 2026-12-23).** A ring around the onroad brand emblem shows the driving
personality: Aggressive yellow, Standard green, Relaxed blue. Drawn as the retired lane-keeping ring was (commit 88a5660^,
`ui_mod/exp_button.py`): `draw_ring(centre, radius - 12, radius, 0, 360, 36, colour)`, radius = half the 192 px emblem
circle, between the black circle and the icon. Colours: yellow (255, 214, 0), green (76, 175, 80, the old ring's), blue
(33, 150, 243). In `brand_emblem.on_render_overlay`, from `ui_state.sm['selfdriveState'].personality` every frame, so a
long press of RESUME shows at once. Shown whenever the emblem is, engaged or not (the setting can be cycled while
disengaged). No ring until selfdriveState has been received this drive: the capnp default is `aggressive` and would flash
yellow: use `ui_state.received_since_started('selfdriveState')` (`sm.seen` stays true across drives, `sm.updated` flickers).
No ring when `ui_state.has_longitudinal_control` is false (personality does nothing there). Any exception or unknown value: emblem without a ring. The black circle and icon must not move or change size.
Tests: each personality's colour and geometry; not received = no ring; changes between frames; unknown value = no ring;
exception = emblem still drawn; no longitudinal control = no ring; draw order circle, ring, icon; one test in
the catpilot-venv set with a real capnp `selfdriveState`. Deliver rendered frames of the three colours. Update ui_mod README/DESIGN.

## Engineer B - speedlimitd, model selector, install

**B1 speedlimitd health.** Same rule and tests as A2 in `planner_hook.on_health_check`.

**B2 model_download registry commands.** One module constant for the driving file names (`['driving_supercombo.onnx']`)
used by `add_model_to_registry` and `scan_upstream_models`. `update_registry_from_github` queries commits per file
(`openpilot/selfdrive/modeld/models/<file>` for `driving_supercombo.onnx` and `dmonitoring_model.onnx`), de-duplicated by
sha, as `model_watch.fetch_commits` does; each commit takes its model type and `files` from the file queried, not from the
commit message: a directory query would register refactors as models. On-device effect: Connect-
on-Device runs `update-registry` at each "check updates" (`handlers/models.py:212`), so `/data/models/model_registry.json`
will again gain upstream entries. They are not offered: `check-updates` and `download` go by the catalog, and the registry
is reachable only when unlocked; pin that with a test. Any failed request: return 1 and leave the registry file untouched,
as today. `model_watch.py` unchanged. Update the DESIGN.md known-issues lines. No network in tests.

**F1 Lane-width input.** Nothing publishes `lane_centering_state`, so `lane_width` is always 0 and `width_class` always
`''`. Remove: `_lc_sub` and its drain block, `lane_width`, `lane_width_class`, `classify_by_width`,
`LANE_WIDTH_CLASS_TABLE`, the 4th return value of `load_speed_table`, the `width_class` argument and voter, the
`[[lane_width_class]]` tables in `cn.toml`, and `laneWidth` / `laneWidthClass` in the `speedLimitState` payload (no reader
in plugins, catpilot or Connect-on-Device: re-check by grep, stop and report if one exists). Tests that only cover the
removed code go; the `mw._lc_sub = None` lines go.
Proof: `infer_speed_from_road_type` from 7400359 with `width_class=''` equals the new one over the full product of
highway types x lane counts 0-6 x contexts x OSM types x country tables, both type lists including `''`, `motorway_link`,
`trunk_link`, `service` and an unknown string (scratchpad script, output in the report). The payload key-set test is
edited, not deleted. On the car (PM, done 2026-12-23): all 50,784 `speedLimitState` messages of 5cb, 5e7, 5e9, 5eb and
5ef have `laneWidth` 0.0 and `laneWidthClass` `''`, and the C3 has no `lane_centering` runtime directory.

**F2** Remove `speedlimit_cmd_ui` from the `_cmd_sub` topic list (no publisher); its test uses `speedlimit_cmd_car`.
Remove `ui_overlay.on_state_subscriptions` (not in plugin.json) and its two tests. `ui_mod`'s hook of the same name stays.

**F3** `custom_capnp.py`: remove `inject_event_names` and `event_names` from `collect_cereal` and `main` (no plugin
declares it; its insertion pattern no longer matches on 1.0), and the `cereal.event_names` line in
`docs/INTEGRATION_ARCHITECTURE.md`. Slot, service and safety-model injection must give byte-identical
files: run old and new against a copy of catpilot's `cereal/` + `car.capnp` with the real plugins dir and compare; also with one plugin `.disabled`, and a second (idempotent) run.

**F4** `install.sh`: remove `overlay_ui` and `overlay_opendbc` (the repo has no `overlays/`) and fix the header and step
numbers. Keep `restore_removed_overlays` and everything else. `bash -n`, the existing install tests, and
`install.sh --dry-run --target <tmp> --plugins-dir <tmp>` old vs new: the output must differ only in nothing or removed
overlay lines (it runs at every boot under `set -e`, so a dangling call must be caught here).

**F5** Delete `docs/speedlimitd_active.jpg` and `docs/speedlimitd_inactive.jpg` (unreferenced).

## PM verification
1. Read both diffs; confirm no file on the "not touched" list changed.
2. Rerun: full plugins suite (split in parallel), catpilot-venv set (93), F1 and F3 proofs, the F3 `.disabled` and second-run
   variants, the F4 dry-run diff, the B2 catalog-gate test.
3. Grep for every removed name.
4. Look at the three rendered ring colours.
5. Director gate 2. Then stop: deploying (this batch + the 2026-12-22 docs cleanup + POP change) needs the user's go.

## Risks
- Health fix hides a real crash: no, onroad and dead still warns.
- A user with an unset Road Info param sees the toggle move to OFF: it matches what the screen already did.
- Rollback: plugins 6dbb54f (what the C3 runs).

**Worktrees:** engineer A `plugins-fix-a`, engineer B `plugins-fix-b`, both from the current head; the PM merges.
**Out of scope:** the speedlimitd curve changes (own plan, starts after this batch is merged).
