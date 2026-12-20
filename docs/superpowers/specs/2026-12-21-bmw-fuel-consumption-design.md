# BMW E9x fuel consumption: HUD instant + Home last drive

Date: 2026-12-21. Status: design agreed with the user in conversation; awaiting plan approval.

## Intent

The user wants to see fuel consumption on the C3: an instantaneous value on the onroad HUD, and the
average for the last drive on the Home screen when ignition is off. The cluster's own average is
on K-CAN and not reachable from the C3, so catpilot computes its own from the DME's injected-fuel
counter.

## Source and calibration (done 2026-12-21)

- `EngineData` 0x1D0 (DME, PT-CAN, src 0, 10 Hz) bytes 4-5 little-endian = `IJV_FU`, a 16-bit
  injected-fuel counter that wraps about once a minute.
- Calibrated against the 2026-12-12 fill-up (316,614 km, 63 L) over 22 routes / 345 km on the C3:
  0.95-0.98 uL/count by the fill anchor, 0.953 by regression on the 0x330 tank level. Use the
  nominal **1.0 uL/count**, within the gauge's error.
- The DBC has the wrong scale for `IJV_FU` (`(1,-48) "C"`, copied from the temps). Fix it to
  `(1,0) [0|65535] "uL"` in the plugin DBC. The DBC factor IS the calibration (user: share the DBC
  with the corrected factor); code reads it from the DBC, no constant in code, and wraps at
  `65536 * factor`.

## Decisions (user)

- **HUD**: instantaneous consumption replaces the oil temperature row. Oil temperature leaves the
  HUD completely (no warning fallback: "it's usually below the coolant temp"). Coolant stays on top.
- **Plugin bus**: a new topic `bmw_fuel` at 2 Hz. `bmw_temps` is unchanged (COD's hud_data still
  reads `oil` from it).
- **Home**: a fourth cell in ui_mod's existing "Last Drive" row showing the drive's average
  **L/100 km**, e.g. `27 km | 42 Min | 93% engaged | 9.1 L/100km`.
- **Generic contract**: the car plugin writes the drive's fuel to a small file; ui_mod reads it if
  present and matching. ui_mod stays brand-agnostic; F/G platforms can write the same file later.

## Design

### carstate (card process)

- Every update, take all new `IJV_FU` values since the last update (`cp_PT.vl_all`), add
  `(new - prev) & 0xFFFF` to a counter. Skip a delta (re-seed) when no frame arrived for > 1 s.
- Keep a 1 s sliding window of (time, counts) for the instantaneous rate, plus a running total for
  the drive (since card start).
- Publish `bmw_fuel` every 0.5 s:
  `{'lph': float, 'l100': float | None, 'drive_l': float}`
  - `lph` = window counts/s x 1e-6 x 3600 (L/h)
  - `l100` = `lph / v_kmh x 100` when `vEgo >= 5 km/h`, else `None`
  - `drive_l` = drive total counts x 1e-6
- No 0x1D0 data yet (engine off / just started): don't publish.

### HUD (ui_overlay.py, UI process)

- Subscribe to `bmw_fuel` (cached like `bmw_temps`). Second row of the block always shows the unit
  L/100km (user 2026-12-21: no L/h switch, keep the text stable): `l100` as `6.2 L`, capped at
  `99.9` so the width stays bounded (my call; pulling away at 6 km/h gives > 100); `-- L` when
  `l100` is None (below 5 km/h). One decimal (user). White text (no thresholds). `lph` stays in the
  payload for logging only. Imperial units: show the same metric values (my call; the E90 is metric and
  mpg would need a separate format; revisit if asked).
- No fuel data, or older than 3 s: the row shows `-- L` (my call).
- Fixed block width from the template `88.8 L`, text right-aligned, so the block and the DTC
  icon (placed from the block's left edge, sized to its height) never move. The block gets wider
  (~150 -> ~215 px); mock-up approved with the short unit `L` (user). Coolant stays an integer:
  `TEMP_ENG` has 1 degC resolution on CAN, a decimal would always read .0.
- Oil temperature drawing and `_oil_color` are removed from the overlay. The Driving-panel
  toggle is renamed "Engine Data Overlay" (user 2026-12-21) and keeps controlling the whole block;
  its param key stays `TemperatureOverlay` to keep users' setting.

### Last drive fuel (BMW plugin UI side + ui_mod)

- BMW `on_ui_state_tick` tracks the `started` edge: on rising edge record `start_time = time.time()`;
  while started keep the latest `drive_l` from `bmw_fuel`; on falling edge write
  `/data/plugins-runtime/.last_drive_fuel.json` atomically (tmp + replace):
  `{'version': 1, 'drives': [{'start_time': float, 'fuel_l': float}, ...]}`, newest last, last 20
  kept, so a short ignition cycle that DriveTracker skips can't remove the entry of the drive Home
  still shows. `fuel_l` = drive_l minus the first drive_l seen after the edge (UI restart mid-drive).
  Nothing written if no fuel data came.
- ui_mod `DriveStatsWidget._render_last_drive_row`: read the file; show the fourth cell
  `f"{fuel_l / km * 100:.1f}"` + `L/100km` only when an entry has `abs(start_time - drive.start_time) < 2 s` (same UI update stamps both)
  and the drive distance >= 1 km (below that the average is meaningless; my call). Otherwise three
  cells as today. Re-read on mtime change like `.last_drive.json`.

## Non-goals

- No change to COD (its HUD overlay keeps showing oil from `bmw_temps`).
- No cluster average, no trip/tank history, no mpg, no colour thresholds.
- No 0x330 odometer/tank/range use (possible later).
- catpilot repo untouched (plugins only).

## Risks

- `vl_all` holds every frame of the current update (verified, gate 1); values are floats (cast to int).
- Fuel burned before card starts (C3 boot) is missed; small (seen as the ~4 % calibration gap).
- The start_time match: DriveTracker and the BMW tracker stamp the same `ui_state.update()` edge in
  the UI process; 2 s tolerance.
