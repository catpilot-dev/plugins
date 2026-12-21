# BMW K-CAN on panda bus 2 (100 kbit/s) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** pandad keeps panda bus 2 at the speed in param `CanSpeedBus2Kbps` whenever the panda is not SILENT (at connect and re-applied every tick after an MCU reset), and a default-off BMW toggle with a confirmation sets it to 100 for a K-CAN-modified harness box.

**Architecture:** catpilot pandad reads the param once at start, sends control 0xde in `connect()`, and in `send_panda_states` re-sends it before the SILENT -> NO_OUTPUT step whenever `can_health[2].can_speed` differs (LOGW only on the first mismatch of a streak, so a read-back that never matches can't flood the log). The BMW plugin's Driving panel writes/deletes the param (ConfirmDialog on enable; row hidden if the key is unknown). Takes effect after a reboot.

**Tech Stack:** C++ (pandad, scons), Python plugin UI, pytest.

**Spec:** `docs/superpowers/specs/2026-12-21-bmw-kcan-bus2-design.md`

## Global Constraints

- catpilot branch `rebase/v1.0` (HEAD 525453def4), plugins branch `rebase/v1.0` (HEAD b68b67d). Local commits only; no push, no deploy.
- Param key exactly `CanSpeedBus2Kbps`, PERSISTENT, string; valid values {10, 20, 50, 100, 125, 250, 500, 1000}; absent / invalid = do nothing (stock 500).
- Control: `control_write(0xde, bus, speed_kbps * 10)`. Do NOT touch `set_can_fd_auto` (gate 1).
- Toggle default OFF; ON opens a ConfirmDialog (text from the spec; confirm button "Enable"), confirm writes "100", cancel leaves it off; OFF deletes the key. Exact title "K-CAN on CAN2". Unknown key (`UnknownKeyName`) -> row not shown, nothing raises.
- Worker: Tasks 1-2 engineer, Task 3 PM. No Co-Authored-By.

## Review Focus

1. Invalid param ("abc", "0", "300", "") must leave bus 2 untouched: Task 1 `parse` tests.
2. Param absent (every non-BMW / unmodified install) = zero behaviour change: no 0xde, fd-auto unchanged: Task 1 test.
3. Panda MCU reset (no reconnect in this tree): the loop re-applies the speed before leaving SILENT: Task 1 `can_speed_needs_fix` tests + placement review (before `pandad.cc` SILENT -> NO_OUTPUT).
4. Toggle OFF must delete the key, not write "500" or "0": Task 2 test.
5. Catpilot without the key (version skew) must not break the Driving panel: Task 2 `test_unknown_key_hides_row`.

---

### Task 1: pandad bus-2 speed from param (catpilot)

**Files:**
- Modify: `openpilot/common/params_keys.h` (add `{"CanSpeedBus2Kbps", {PERSISTENT, STRING}}`, keep sorting)
- Modify: `openpilot/selfdrive/pandad/panda.h`, `panda.cc` (`void set_can_speed_kbps(uint16_t bus, uint16_t speed_kbps)`)
- Modify: `openpilot/selfdrive/pandad/pandad.cc`: read the param once in `pandad_main_thread` (or a static), apply in `connect()`, enforce in `send_panda_states` before the SILENT -> NO_OUTPUT line
- Create test: `parse_can_speed_kbps` and `can_speed_needs_fix` live header-only (inline, e.g. in `panda.h` or a new `can_speed.h`), because the C++ test target links only libpanda (panda.cc, spi.cc), not pandad.cc (gate 1). Test with `openpilot/common/tests/native_test.h` next to `tests/test_pandad_canprotocol.cc` via scons; if scons can't build on the dev box, a standalone `g++` compile of the header-only test replaces it (say which ran).

**Interfaces:**
- Produces: param key `CanSpeedBus2Kbps`; `parse_can_speed_kbps`; `bool can_speed_needs_fix(std::optional<uint16_t> desired, uint16_t current_kbps)`; LOGW lines `"CAN bus 2 speed set to %d kbps"` (connect) and `"CAN bus 2 speed %d -> %d kbps re-applied"` (loop).

- [ ] Step 1: tests for `parse_can_speed_kbps`: "100" -> 100, "500" -> 500, "" / "abc" / "0" / "300" / "100x" -> nullopt; `can_speed_needs_fix`: (nullopt, 500) -> false, (100, 100) -> false, (100, 500) -> true.
- [ ] Step 2: run -> FAIL.
- [ ] Step 3: implement as in Files/Interfaces. Report how the C3 gets the rebuilt pandad (on-device build at boot after the catpilot reset?) and whether the C++ test ran on the dev box (binaries there date from Nov 2; if it can't build, say what replaces it).
- [ ] Step 4: tests PASS; `scons -j8 openpilot/selfdrive/pandad` (or the repo's documented build for pandad) builds clean; existing pandad Python tests that run without hardware still pass.
- [ ] Step 5: commit (catpilot) `pandad: optional CAN bus 2 speed from CanSpeedBus2Kbps`.

### Task 2: BMW Driving-panel toggle (plugins)

**Files:**
- Modify: `plugins/bmw_e9x_e8x/register.py` (new toggle after "Fault Code Scan")
- Test: `plugins/bmw_e9x_e8x/tests/test_hooks.py` (title list and row tests, same pattern as the Fault Code Scan rows)

**Interfaces:**
- Consumes: param key from Task 1 (via `openpilot.common.params.Params`, lazy import inside the callback/reader).
- Produces: `_on_kcan_toggle(state: bool) -> None` (ON -> ConfirmDialog, see `dtc_ui.py:465` for the dialog pattern in this plugin; the toggle shows ON only after confirm), `_kcan_state() -> bool | None` (True/False from the param, tolerant of bytes/None; None when `UnknownKeyName` -> row omitted).

- [ ] Step 1: tests: title list includes "K-CAN on CAN2" after "Fault Code Scan"; ON + confirm -> `put("CanSpeedBus2Kbps", "100")`; ON + cancel -> no put, toggle back off; OFF -> `remove("CanSpeedBus2Kbps")`; initial state reflects the param; `test_unknown_key_hides_row` (Params raising UnknownKeyName -> no K-CAN row, the other vehicle rows still present, nothing raised); description contains "reboot".
- [ ] Step 2: run -> FAIL.
- [ ] Step 3: implement (Params stubbed in tests the way test_hooks stubs other openpilot modules).
- [ ] Step 4: bmw suite + whole plugins repo PASS.
- [ ] Step 5: commit (plugins) `bmw: K-CAN on CAN2 toggle (bus 2 at 100 kbit/s)`; docs: README toggle line, DESIGN.md (bus map CAN2 = K-CAN optional, the param contract, the relay warning, the stale-param and lost-param ways back).

### Task 3 (PM): verification and deploy staging

- Rerun all tests; Director gate 2.
- Deploy only with the user's go, staged per the spec's Verification (stage 1 OFF on the stock box; stage 2 box modified, ON + reboot, `canSpeed == 100`, LOGW present; stage 3 K-CAN spliced: NOT-engaged capture with the engine RUNNING (DME/DSC awake), bus-2 IDs vs {0x0AA, 0x193, 0x200, 0x1A0, 0x22F, 0x432} -> any present = stop for the bmw.h bus filter project; else drive, `canState2` errors 0, INPA/ISTA scan of FRM/JBBF/KOMBI). catpilot deploy: reboot, re-seal ro, check branch + DisableUpdates.
