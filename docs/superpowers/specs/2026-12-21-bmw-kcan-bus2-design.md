# BMW E9x K-CAN on panda bus 2: safe bus speed

Date: 2026-12-21. Status: rev 2 after gate 1 REVISE (round 1).

## Intent

The user is adding the E90 K-CAN (body CAN) to the comma harness box as CAN2 (CAN0 PT-CAN, CAN1
F-CAN, CAN2 K-CAN) to read body data later. K-CAN on E9x is the 100 kbit/s low-speed
fault-tolerant CAN. The panda runs every bus at 500 kbit/s by default and pandad never changes it;
a non-silent panda at 500 kbit/s on a 100 kbit/s bus sends active error frames (up to ~128 per CAN
controller init) and can disturb body modules and set K-CAN fault codes. This project makes bus 2
run at the configured speed whenever the panda is not SILENT, before K-CAN is wired in.

Out of scope: decoding K-CAN messages (later project); the harness box modification (user's
hardware work, instructions given separately: lift K1 pins 3/7, remove R7, no 120 R on K-CAN,
splices X15003 K_CAN_H / X15004 K_CAN_L in the driver-footwell loom next to X10548/49/50; KL15 wire
stays, user 2026-12-21).

## Facts checked in the code (corrected at gate 1)

- panda boots in SAFETY_SILENT (`can_silent = true`). Every other mode (NO_OUTPUT, ELM327, car
  modes) is non-silent (`panda/board/main.c`). The relay is at rest (CAN0 bridged to CAN2 on the
  stock box) in SILENT, NO_OUTPUT and ELM327.
- Bus speed: control 0xde, `param1` = bus, `param2` in 100 bit/s units (`speeds[]`, 1000 =
  100 kbit/s valid); applied at once; `can_init`/`can_init_all` re-apply `bus_config`, so no mode
  or orientation change resets it. Only an MCU reset (firmware default 5000) or a host-side Python
  `Panda()` connect (sets all buses to 500) changes it. `canSpeed` in `can_health` reads back kbps.
- pandad connects ONCE (`connect()`); after a spontaneous panda MCU reset there is no reconnect:
  the panda comes back SILENT at 500 and `send_panda_states` sets NO_OUTPUT within 100 ms
  (`pandad.cc:183`). So the speed must be enforced in the loop, not only in `connect()`.
  `send_panda_states` reads `can_health[i]` for every bus each tick, before that line.
- OBD multiplexing (ELM327 param 0) moves **bus 1**, not bus 2: bus 2 is on the CAN2 pins (K-CAN)
  in every mode.
- BMW panda safety has no forwarding (`.fwd = NULL`), but `bmw_rx_hook` reads 0x193/0x200
  (controls_allowed latch), 0x1A0 (speed / vehicle_moving), 0x0AA (gas_pressed) from ANY bus, and
  0x22F on bus 2 (`BMW_AUX_CAN`). The PSA CAN-ignition matcher in `opendbc/safety/ignition.h`
  listens to 0x432 on bus 2. Bus 2 has been dead under bmw safety until now; live K-CAN frames with
  these IDs (the E9x gateway is reported to repeat some PT-CAN IDs on K-CAN) would feed them.
- panda CAN ignition matchers: GM, Rivian, Tesla, Mazda, VW MEB, PSA; no BMW. KL15 stays wired.

## Design

- **catpilot (pandad)**:
  - `Panda::set_can_speed_kbps(uint16_t bus, uint16_t speed_kbps)` -> `control_write(0xde, bus,
    speed_kbps * 10)`.
  - Pure `std::optional<uint16_t> parse_can_speed_kbps(const std::string &)`: valid {10, 20, 50,
    100, 125, 250, 500, 1000}, else nullopt.
  - Read param `CanSpeedBus2Kbps` once at pandad start (toggle takes effect after a reboot).
  - `connect()`: if set, `set_can_speed_kbps(2, v)` + LOGW. No `set_can_fd_auto` change (it only
    selects FD framing on TX and is indexed by CAN number, not bus).
  - `send_panda_states`: after reading `can_health`, BEFORE the SILENT -> NO_OUTPUT line: if set
    and `can_health[2].can_speed != v`, call `set_can_speed_kbps(2, v)` and LOGW (re-applies after
    an MCU reset before the panda leaves SILENT). Decision in a pure helper
    `bool can_speed_needs_fix(std::optional<uint16_t> desired, uint16_t current_kbps)`.
  - Key `CanSpeedBus2Kbps` PERSISTENT STRING in `params_keys.h` (precedent:
    `CatpilotMutedAlerts`).
- **BMW plugin (user 2026-12-21: option B, a visible toggle "for debug")**: Driving-panel toggle
  "K-CAN on CAN2", default OFF. Turning it ON opens a ConfirmDialog ("Only on a harness box
  modified for K-CAN (relay contacts removed from CAN2). On an unmodified box CAN2 is bridged to
  PT-CAN and this disturbs PT-CAN. Takes effect after a reboot."); confirm writes
  `CanSpeedBus2Kbps="100"`, cancel leaves it off. OFF deletes the key (no dialog). If the key is
  unknown to this catpilot (`UnknownKeyName`) the row is not shown and nothing raises (the rest of
  the vehicle rows stay).
- **Why default OFF**: on a stock box CAN2 is bridged to PT-CAN whenever the relay is at rest
  (SILENT / NO_OUTPUT / ELM327), so 100 kbit/s there puts error frames onto PT-CAN.

## Verification

- Tests: `parse_can_speed_kbps`, `can_speed_needs_fix` (C++ test if the pandad test harness builds
  on the dev box, else the engineer states the replacement); plugin toggle (confirm writes "100",
  cancel writes nothing, OFF deletes, unknown key hides the row without raising).
- Build: pandad builds; how the C3 gets the rebuilt pandad (on-device scons at boot after the
  catpilot reset) confirmed in the report.
- On the C3, staged (each stage only with the user's go):
  1. Deploy, toggle OFF, stock box: behaviour unchanged, `canState2.canSpeed == 500`.
  2. User modifies the box (K-CAN not spliced); toggle ON + reboot: `canSpeed == 100` on bus 2,
     buses 0/1 at 500, the pandad LOGW line present; a normal drive. (This is the first proof of
     the ON path; it cannot be done on a stock box safely.)
  3. User splices K-CAN. **Gate before the first engaged drive**: ignition on, NOT engaged, capture
     ~2 min of rlog; list bus-2 IDs against {0x0AA, 0x193, 0x200, 0x1A0, 0x22F, 0x432}. If any is
     present, stop: a `bus == BMW_PT_CAN` filter in `bmw.h` (panda firmware rebuild + flash, its
     own gate) comes first. If none: drive, check `canState2` error counters stay 0 / no bus-off,
     INPA/ISTA scan of FRM/JBBF/KOMBI for new K-CAN fault codes.

## Risks and ways back

- **Stale param**: the key is generic and persistent; the toggle is only visible for a BMW with
  the plugin enabled. With the plugin disabled, a swapped box or another car, 100 kbit/s would stay
  on a CAN2 that may be bridged to CAN0. Way back: toggle OFF before swapping, or
  `rm /data/params/d/CanSpeedBus2Kbps` + reboot. Documented in the plugin DESIGN.md/README.
- **Param lost on a modified box** (fresh install / params reset with K-CAN spliced): bus 2 back
  at 500 on K-CAN. Way back: re-enable the toggle; documented next to the hardware note.
- **Python `Panda()` connects** set all buses to 500 (library `connect()`). `pandad.py` makes such
  connects (start-up health loop, `panda_ready()`) and on the C3 they are NOT preceded by a panda
  reset: c3_compat 9b removes `HARDWARE.reset_internal_panda()` on tici, so on a warm pandad or
  manager restart the panda can still be non-silent (heartbeat window 5 s ignition on / 2 s off).
  Fix: `pandad.py` wraps `Panda.connect` (`can_speed.py: keep_bus2_speed`) and re-applies
  `CanSpeedBus2Kbps` to bus 2 right after every Python connect (same validation as `can_speed.h`,
  shared cases in `test_can_speed.{cc,py}`); param absent = no extra write. Remaining window: the
  one control transfer between the library's bus-2 write and ours (about a millisecond, not
  measured). `tools/scripts/car/*.py` are not covered: don't run them with K-CAN spliced while the
  panda is non-silent. A cold boot is unaffected (the panda boots SILENT and native `connect()`
  sets 100 first).
- **MCU reset**: covered by the loop enforcement (re-applied while still SILENT).
- **High-speed transceiver on a fault-tolerant bus**: receive works; the panda ACKs (not silent).
  Acceptable at the right bit rate; per-bus silent mode in firmware is the fallback (out of scope).
- catpilot change needs a catpilot deploy + reboot and a rebase-ledger entry.
