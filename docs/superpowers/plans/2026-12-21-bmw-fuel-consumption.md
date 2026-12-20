# BMW Fuel Consumption (HUD instant + Home last drive) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Show instantaneous fuel consumption in place of oil temperature on the onroad HUD, and the last drive's average L/100 km on the Home screen.

**Architecture:** carstate (card) integrates the DME `IJV_FU` counter with a pure `FuelMeter` and publishes plugin-bus topic `bmw_fuel` at 2 Hz. The BMW UI overlay draws it and, on the onroad->offroad edge, writes `.last_drive_fuel.json`; ui_mod's Last Drive row shows a fourth cell when that file matches the drive.

**Tech Stack:** Python, opendbc CANParser (`vl_all`), plugin bus (`PluginPub`/`PluginSub`), raylib UI, pytest (`PYTHONPATH= uv run pytest`).

**Spec:** `docs/superpowers/specs/2026-12-21-bmw-fuel-consumption-design.md`

## Global Constraints

- Repo: plugins only, branch `rebase/v1.0`. catpilot and COD untouched. No pushes, no deploys.
- Calibration factor lives ONLY in the plugin DBC (user 2026-12-21: shareable DBC): `IJV_FU : 32|16@1+ (1,0) [0|65535] "uL"`; code reads the factor from the DBC and wraps at `65536 * factor` (exact for non-integer factors); re-seed after > 1.0 s without a frame.
- `bmw_fuel` payload exactly `{'lph': float, 'l100': float | None, 'drive_l': float}`, published every 0.5 s; `l100` only when vEgo >= 5 km/h.
- `bmw_temps` payload unchanged (COD reads `oil`).
- HUD text always L/100km written as the short unit `L` (user 2026-12-21: no L/h, stable text, "99.9 L for short as 99.9 L/100km"), value and unit in the same 64 px font, one string: `f"{min(l100, 99.9):.1f} L"`; `"-- L"` when `l100` is None (< 5 km/h), no data, or older than 3.0 s; white. One decimal.
- File `PLUGINS_RUNTIME_DIR/.last_drive_fuel.json` = `{'version': 1, 'drives': [{'start_time': float, 'fuel_l': float}, ...]}`, newest last, at most `MAX_DRIVES = 20` entries (a skipped short ignition cycle appends an entry but cannot remove the one matching the drive Home still shows; gate 1 must-fix 1), written atomically (tmp + `os.replace`). `PLUGINS_RUNTIME_DIR` from `plugins/config.py`.
- Home cell `f"{fuel_l / km * 100:.1f}"` + unit `L/100km`; shown only when some entry has `abs(entry.start_time - drive.start_time) < 2.0` (nearest wins; both stamps come from the same `ui_state.update()` in the UI process) and drive distance >= 1000 m.
- HUD block width fixed: row width = max(coolant text, template `"88.8 L"`) measured once per font; text right-aligned; the returned rect is identical for every fuel value (gate 1 must-fix 2: the DTC icon is placed from `temps_rect.x`).
- All tasks 1-4: worker = engineer. Task 0 and 5: PM.
- ALL UI imports lazy (inside functions); no Co-Authored-By in commits.

## Review Focus

1. Counter wrap inside the 1 s window (65530 -> 4) must count 10, not -65526: Task 1 test `test_wrap`.
2. card restart / CAN gap mid-drive: first frame after a > 1 s gap must not add a huge delta: Task 1 `test_gap_reseeds`.
3. Overrun fuel cut (counter flat while moving) shows `0.0 L`, not `--`: Task 1 `test_flat_counter_is_zero` + Task 2 `test_zero_renders_value`.
4. Stale fuel entry must not show under a newer drive (Task 4 `test_mismatched_start_time_hides_cell`), and a skipped short ignition cycle after a real drive must keep the real drive's cell (Task 3 `test_skipped_cycle_keeps_previous_entry` + Task 4 `test_match_older_entry`).
5. Corrupt / missing fuel file must not break the Home widget: Task 4 `test_corrupt_file_three_cells`.

---

### Task 0 (PM, DONE 2026-12-21): HUD + Home mock-up for the user, before Task 2

- Render with the scratchpad mock approach: HUD bottom row at its widest (long road name bottom-centre from `road_info_overlay`, red DTC icon, block with `88°C` / `99.9 L`), plus `6.2 L` and `-- L` variants; Home Last Drive row with the 4th cell. Copy to `~/Downloads/fuel_mock/`. The user approves the layout (value/unit sizes may change here: e.g. unit in a smaller font to narrow the block); Task 2's numbers follow that decision. Outcome: single 64 px string `99.9 L` (block ~215 px wide, template `88.8 L`); coolant stays integer (`TEMP_ENG` is 1 degC per bit on CAN); Home cell keeps the unit `L/100km`.

### Task 1: FuelMeter + DBC fix + carstate publish

**Files:**
- Create: `plugins/bmw_e9x_e8x/bmw/fuel.py`
- Modify: `plugins/bmw_e9x_e8x/dbc/bmw_e9x_e8x.dbc:364` (`IJV_FU : 32|16@1+ (1,0) [0|65535] "" XXX`)
- Modify: `plugins/bmw_e9x_e8x/bmw/carstate.py` (next to the `bmw_temps` publish, ~line 268)
- Test: `plugins/bmw_e9x_e8x/tests/test_fuel.py`

**Interfaces:**
- Produces: `class FuelMeter` in `bmw/fuel.py`:
  - `add(t: float, counter: int) -> None` (one 0x1D0 frame, monotonic seconds)
  - `payload(v_ego: float, now: float) -> dict | None` (None until two frames seen, or when the newest frame is older than `GAP_S` at `now`; else the `bmw_fuel` dict)
  - `FuelMeter(factor: float)` (uL per count, read from the DBC); constants `WINDOW_S = 1.0`, `GAP_S = 1.0`, `MIN_L100_KMH = 5.0`
- carstate: touch `cp_PT.vl["EngineData"]` first (registers the message; `vl_all` is a plain dict and raises KeyError otherwise), then feeds `int(v)` for every value of `cp_PT.vl_all["EngineData"]["IJV_FU"]` (parser values are floats; `&` on a float raises) with the update time, publishes `PluginPub('bmw_fuel')` every 0.5 s when `payload()` is not None, inside the same try/except pattern as `bmw_temps`.

- [ ] **Step 1: Write failing tests** in `tests/test_fuel.py`:
  - `test_rate_lph`: frames every 0.1 s, +100 counts each, for 2 s -> `payload(0)['lph'] == pytest.approx(3.6)` and `l100 is None`.
  - `test_l100`: same feed, `payload(25.0)` (90 km/h) -> `l100 == pytest.approx(3.6 / 90 * 100)`.
  - `test_below_5kmh_no_l100`: `payload(5/3.6 - 0.01)['l100'] is None`.
  - `test_wrap`: counters 65530 then 4 -> `drive_l == pytest.approx(10e-6)`.
  - `test_gap_reseeds`: +100/0.1 s for 1 s, then a frame 2 s later at +5000 -> `drive_l` grows by the first second only (`pytest.approx(1000e-6)`).
  - `test_flat_counter_is_zero`: constant counter -> `lph == 0.0`, `l100 == 0.0` at 20 m/s.
  - `test_no_data_none`: fresh meter -> `payload(10, now) is None`; after one frame still None.
  - `test_frozen_source_none`: frames stop; `payload(10, last_t + 1.1) is None`.
  (All payload calls take `now`.)
  - `test_dbc_ijv_fu_raw_counter`: parse the plugin DBC text, the `IJV_FU` line contains `(1,0) [0|65535] ""`.
  - `test_carstate_publishes_bmw_fuel`: drive `CarState.update` with the `_Rig` pattern in `tests/test_stalk_reengage.py`; its fake parser gains a `vl_all` that mimics the real one (float values, a fresh per-update list, KeyError for a message not yet touched via `vl`). Drive updates with `vl_all` 0x1D0 values and assert a `bmw_fuel` send with the three keys; `bmw_temps` payload still has `oil`.
- [ ] **Step 2:** `PYTHONPATH= uv run pytest plugins/bmw_e9x_e8x/tests/test_fuel.py -v` -> FAIL (no module).
- [ ] **Step 3:** Implement `FuelMeter` (deque window of (t, cumulative counts); rate = window counts / window span, span >= 0.5 s else use what's there; lph = counts/s * 1e-6 * 3600). Fix the DBC line. Wire carstate.
- [ ] **Step 4:** Rerun -> PASS; whole bmw suite `PYTHONPATH= uv run pytest plugins/bmw_e9x_e8x -q` -> no new failures.
- [ ] **Step 5:** Commit `bmw: fuel meter from IJV_FU, publish bmw_fuel at 2 Hz`.

### Task 2: HUD second row = consumption

**Files:**
- Modify: `plugins/bmw_e9x_e8x/ui_overlay.py` (`_read_temps`, `_draw_temps`, remove `_oil_color`, module docstring)
- Test: `plugins/bmw_e9x_e8x/tests/test_dtc_ui.py` class `TestOverlayWiring` (reuse its `ov` fixture) or new `tests/test_fuel_ui.py` with the same loader

**Interfaces:**
- Consumes: `bmw_fuel` payload from Task 1.
- Produces: `_read_fuel() -> dict | None` (latest payload, None if none or older than `FUEL_STALE_S = 3.0` by `time.monotonic()`), `fuel_text(payload: dict | None) -> str`.

- [ ] **Step 1: Failing tests:**
  - `test_fuel_text`: `fuel_text({'lph':0.9,'l100':None,'drive_l':0}) == "-- L"`; `fuel_text({'lph':5.4,'l100':6.24,'drive_l':0}) == "6.2 L"`; `fuel_text({'lph':30,'l100':250.0,'drive_l':0}) == "99.9 L"`; `fuel_text(None) == "-- L"`.
  - `test_zero_renders_value`: `fuel_text({'lph':0.0,'l100':0.0,'drive_l':0}) == "0.0 L"`.
  - `test_block_draws_coolant_and_fuel_not_oil`: with temps (88, 96) and a fuel payload, the drawn strings are `"88°C"` and `"6.2 L"`; `"96°C"` is not drawn; `_draw_temps` returns a rect.
  - `test_rect_width_stable`: the rect returned by `_draw_temps` is identical for payloads giving `-- L`, `6.2 L`, `99.9 L`.
  - `test_zero_celsius_still_draws`: a received temps message with coolant 0 -> block drawn.
  - `test_stale_fuel_shows_dashes`: payload older than 3 s -> `"-- L"` drawn, block still returned (size kept).
  - Existing `_draw_temps` tests in `test_dtc_ui.py` (~835, 883-907) are EDITED for the received-flag representation, keeping their intent (None when overlay off / no data; icon drawn on every path). `test_hooks.py` lines ~234, 253-257, 308-316 look rows up by 'Temperature Overlay': update them to 'Engine Data Overlay' (don't delete); that covers the rename test.
- [ ] **Step 2:** Run -> FAIL.
- [ ] **Step 3:** Implement: `PluginSub(['bmw_fuel'])` cached like `_temp_sub`; second row draws `fuel_text(_read_fuel())` in white (`rl.Color(255,255,255,220)`), fixed-width block per Global Constraints (sizes per Task 0). Block shows once any `bmw_temps` message was received (flag, not the `coolant == 0` sentinel, so a real 0 °C cold start still draws). Update the docstring; rename the Driving-panel toggle title in `register.py:188` from "Temperature Overlay" to **"Engine Data Overlay"** (user 2026-12-21) with description "coolant temperature and fuel consumption"; same wording for the `TemperatureOverlay` entry in `plugin.json`, README and DESIGN.md. The param key stays `TemperatureOverlay` (keeps users' setting). Test `test_toggle_title_engine_data_overlay` in the existing register/Driving-panel tests.
- [ ] **Step 4:** Run the overlay tests + whole bmw suite -> PASS.
- [ ] **Step 5:** Commit `bmw: HUD shows instantaneous fuel consumption instead of oil temp`.

### Task 3: Write `.last_drive_fuel.json` on the offroad edge (BMW UI side)

**Files:**
- Create: `plugins/bmw_e9x_e8x/fuel_drive.py`
- Modify: `plugins/bmw_e9x_e8x/ui_overlay.py` `on_ui_state_tick` (call the tracker; keep LKA behaviour; exceptions swallowed)
- Test: `plugins/bmw_e9x_e8x/tests/test_fuel.py`

**Interfaces:**
- Consumes: `_read_fuel()` semantics from Task 2 (latest payload; the tracker may take the payload as an argument).
- Produces: `class DriveFuelTracker` with `tick(started: bool, payload: dict | None, now: float) -> None`; on rising edge stores `start_time = now`; the first payload after the edge sets a baseline `drive_l` (UI restart mid-drive: card's total would include fuel before DriveTracker's distance started); while started keeps `fuel_l = last drive_l - baseline`; a `drive_l` below the baseline means card restarted (or a cached payload from the previous run after a quick key off/on): re-baseline to it, and never write a negative `fuel_l`; on falling edge appends `{'start_time', 'fuel_l'}` to the `drives` list (trim to `MAX_DRIVES`; a missing or corrupt file starts a fresh list) in `LAST_DRIVE_FUEL_FILE = os.path.join(PLUGINS_RUNTIME_DIR, '.last_drive_fuel.json')` via tmp + `os.replace`, then clears; writes nothing if no payload was seen. `read_last_drive_fuel(path=LAST_DRIVE_FUEL_FILE) -> dict | None` (None on missing/corrupt/wrong version). `fuel_drive` is not a hook module: a plain lazy `import fuel_drive` inside `on_ui_state_tick`; call the tracker in its own try/except, separate from the LKA status code (`hooks.run` aborts the chain if a callback raises).

- [ ] **Step 1: Failing tests:** `test_writes_on_falling_edge` (tmp path monkeypatched; start 1000.0, payloads drive_l 0.1..2.5, stop -> drives `[{'start_time':1000.0,'fuel_l':2.4}]`, baseline 0.1 subtracted); `test_no_payload_no_file`; `test_skipped_cycle_keeps_previous_entry` (real drive, then a 3 s cycle -> both entries present, newest last); `test_trim_to_max_drives` (22 drives -> last 20); `test_quick_restart_no_negative` (cached payload drive_l 2.5 after the edge, then 0.1, 0.4 -> entry fuel_l 0.3, never negative); `test_append_over_corrupt_file`; `test_atomic_no_tmp_left`; `test_read_corrupt_returns_none`.
- [ ] **Step 2:** Run -> FAIL.
- [ ] **Step 3:** Implement; `on_ui_state_tick` passes `ui_state.started`, `_read_fuel()` and `time.time()`.
- [ ] **Step 4:** Run -> PASS; bmw suite -> PASS.
- [ ] **Step 5:** Commit `bmw: record last drive fuel for the Home screen`.

### Task 4: ui_mod Last Drive fourth cell

**Files:**
- Modify: `plugins/ui_mod/drive_stats.py` `_render_last_drive_row` (+ mtime-cached read of the fuel file, same pattern as `.last_drive.json`)
- Test: `plugins/ui_mod/tests/test_drive_stats_fuel.py` (new; follow `test_drive_tracker.py` stubbing)

**Interfaces:**
- Consumes: the file contract in Global Constraints (ui_mod reads JSON itself; no import from the BMW plugin).
- Produces: pure helper `fuel_cell(drive: dict, fuel: dict | None) -> tuple[str, str] | None` in `drive_stats.py` (`fuel` = the whole file dict; picks the entry nearest `drive['start_time']` within 2.0 s).

- [ ] **Step 1: Failing tests:**
  - `test_cell_matches`: drive `{'start_time':1000,'distance_m':27000}`, fuel `{'version':1,'drives':[{'start_time':1000.5,'fuel_l':2.457}]}` -> `("9.1", "L/100km")`.
  - `test_match_older_entry`: drives `[{'start_time':1000.5,'fuel_l':2.457},{'start_time':5000,'fuel_l':0.01}]` -> still `("9.1", "L/100km")`.
  - `test_mismatched_start_time_hides_cell`: only entry start_time 1000+2.5 -> None.
  - `test_short_drive_hides_cell`: distance_m 999 -> None.
  - `test_corrupt_file_three_cells`: fuel None -> None, and the row renders three columns (stub `_draw_stat_cols`, assert `len(cols) == 3`); with a match `len(cols) == 4`.
- [ ] **Step 2:** Run -> FAIL.
- [ ] **Step 3:** Implement; unit string through `tr("L/100km")`.
- [ ] **Step 4:** `PYTHONPATH= uv run pytest plugins/ui_mod -q` and the whole repo `PYTHONPATH= uv run pytest -q` -> no new failures.
- [ ] **Step 5:** Commit `ui_mod: last drive fuel consumption cell`.

### Task 5 (PM): docs, mock-up, verification

- README / DESIGN.md of bmw_e9x_e8x: HUD block now coolant + consumption; `bmw_fuel` topic; `.last_drive_fuel.json` contract (also a line in ui_mod docs).
- PM reruns all tests; Director gate 2; deploy only on the user's go. On-car check: HUD values plausible (cruise ~5-7 L/100km, idle ~1 L/h warm), Home cell after key-off.
