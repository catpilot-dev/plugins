# BMW E9x/E8x — Design & Implementation

A **car-type plugin**: it supplies a full openpilot car interface (CarState,
CarController, CarParams), a custom lateral controller, a Panda safety model,
and the UI touches (engine data overlay, Driving-panel vehicle items) for the BMW
E8x/E9x family. It carries its own DBC files and does not fork opendbc.

The lateral controller has its own canonical reference —
[LATERAL_CONTROLLER.md](LATERAL_CONTROLLER.md). This document does **not**
repeat it; it covers everything around it.

## How the car interface registers

There is **no `car_helpers` registration hook** (that hook was removed in the
0.11 rebase). Instead `register.py` **monkey-patches opendbc at plugin load
time**: `_register_interfaces()` runs at module-exec time (during
`registry.load_plugin()`, before `card.py` starts fingerprinting) and mutates
opendbc's global dicts in place:

- `opendbc.car.car_helpers.interfaces[BMW_E82 / BMW_E90] = CarInterface`
- `opendbc.car.fingerprints._FINGERPRINTS` / `FW_VERSIONS`
- `opendbc.car.fw_versions` globals (`FW_QUERY_CONFIGS`, `VERSIONS`,
  `MODEL_TO_BRAND`, `REQUESTS`)
- `opendbc.car.values.PLATFORMS`
- `opendbc.car.interfaces.get_torque_params` is **wrapped** to fold in the
  BMW rows from `torque_params.toml`

Because `card.py` holds references to the same dict objects, BMW becomes a
visible car. Disable the plugin and none of this runs, so BMW is simply not
in the system. `device.health_check` (`on_health_check`) reports `ok` only if
`BMW_E90` is present in the `interfaces` dict.

## Fingerprinting — VIN only

Fingerprints are **empty** (`fingerprints.py`: `{}` for both platforms) with
dummy FW entries, which forces opendbc's fuzzy path. `values.py::match_fw_to_car_fuzzy`
reads VIN positions 4–6 (`vin[3:6]`) as the BMW model code and maps it:

- `UF1 / UF2 / UH1` → `BMW_E82`
- `PH1 / PH2 / PK1 / PK2 / PM1 / PM2 / PN1` → `BMW_E90` (covers E90/E91/E92/E93)

Within a platform, `interface.py::_get_params` further reads the live CAN
fingerprint to detect **which cruise ECU** is present and set feature flags
(`BmwFlags`). The ECU status messages are authoritative. The stalk (`0x194`) can
appear on both buses, so its presence on F-CAN is only the fallback for an ECU
that is slow to wake:

| Flag | Meaning | Detected from |
|---|---|---|
| `NORMAL_CRUISE_CONTROL` | NCC ($540) | `0x200` on PT-CAN |
| `DYNAMIC_CRUISE_CONTROL` | DCC ($544) | `0x193` on PT-CAN, or `0x194` stalk on F-CAN, and no LDM |
| `ACTIVE_CRUISE_CONTROL_NO_ACC` | ACC-coded car, LDM present — **not supported** (recognised, cannot engage) | as DCC, but with the LDM (`0x0D5`) on PT-CAN |
| `ACTIVE_CRUISE_CONTROL_NO_LDM` | ACC-coded car, no LDM — **not supported** (recognised, cannot engage) | the fallback: none of `0x200`, `0x193`, or `0x194` on F-CAN seen |
| `STEPPER_SERVO_CAN` | Ocelot servo present | `0x22F` on SERVO-CAN or AUX-CAN (on AUX-CAN: detected only, not driven, see *CAN bus layout*) |

The transmission type (automatic when `0x0B8` or `0x0B5` is seen, else manual)
and one steer-ratio tweak (`0x0BC` seen: 18.5) are also inferred from message
presence. DCC and NCC both set `minEnableSpeed = 30 km/h`.

**The ACC-module variants cannot engage.** `carstate.py` reads the steering angle
and the cruise state only under the DCC and NCC flags. With either ACC flag the
angle stays 0 and `cruiseState.enabled` never becomes true, and without a
`minEnableSpeed` the sub-30 stalk engage never applies either.

### The startup fingerprint query is harmless — no cache

Every boot runs openpilot's full VIN/FW sweep: BMW defines no FW queries, so
`carFw` is empty and stock's cache never applies. Measured on the car
(2026-09-29/30), this is harmless:

- The VIN comes from the DME on **PT-CAN** (0x7DF → 0x7E8, first reply in ~9 ms).
- The OBD-multiplexing part never reaches F-CAN. On the F4 `dos` panda it
  disables the F-CAN transceiver and routes CAN2 to the unconnected OBD pins
  for ~0.5 s (bus-1 RX drops to 0); the ~46 startup errors on `canState1` are
  counted there, not on the F-CAN wires.
- Bus 2 shows the PT-CAN queries only because the harness relay mirrors PT-CAN
  onto it during boot (see *CAN bus layout*).

A persistent fingerprint cache with a deferred PT-CAN VIN check was built on
the suspicion that this sweep caused the F-CAN error storms and DSC codes
(539f5c9), and reverted once the measurements above cleared it: it did not
shorten the ELM327 phase (~6.7 s either way), and the storms were traced to
F-CAN termination instead. Do not rebuild it for that reason.

## Data flow

```
Panda ──CAN──► carstate.py (CarState.update)
                 parses PT-CAN / F-CAN (incl. servo status) → structs.CarState
                 publishes bmw_temps (0.2 Hz) on the plugin bus
                 resume-button state machine → ButtonEvents / speedlimit toggle
                        │
                        ▼
        controlsd  ──► LatControl (custom, controls.lat_controller_init)
                       ──► actuators.torque
                   ──► Longitudinal planner ──► actuators.speed
                       (overwritten to long_plan.vTarget by post_actuators)
                        │
                        ▼
              carcontroller.py (CarController.update)
                 torque → Ocelot STEERING_COMMAND (rate-limited)
                 v_target/accel → DCC cruise-stalk 0x194 bursts
                        │
                        ▼
                 Panda safety (bmw.h) — torque & rate limits, TX allow-list
```

### CAN bus layout

| Bus | Names in `values.py::CanBus` | Traffic |
|---|---|---|
| 0 | `PT_CAN` | harness CAN0: engine, brakes, speed, yaw, transmission, cruise status/stalk, temps |
| 1 | `SERVO_CAN` / `F_CAN` | harness CAN1: Ocelot stepper servo (steering); DCC cruise stalk when DCC is present |
| 2 | `AUX_CAN` | harness CAN2, the relay's camera-side pair — **unconnected on a stock box**; **K-CAN** (body CAN, 100 kbit/s) on a harness without the CAN2 relay bridge (modified box or USB-C breakout), see *K-CAN on CAN2* below |

Measured 2026-09-30 (routes 4a0, 48c). There is no K-CAN tap on this harness. Bus 2
is the harness relay's camera-side pair, joined to CAN0 while the relay is at
rest. It carries an exact copy of PT-CAN during boot (ELM327 / no-output safety),
our own bus-0 TX included, and goes silent the moment `bmw` safety switches the
relay to intercept. CAN1 (F-CAN) passes straight through the harness box with no
relay and no termination.

A servo on `AUX_CAN` is **detected only, not driven**: the fingerprint sets the
servo flag for `0x22F` on bus 2 and the panda allows `0x22E` there, but
`carstate.py` parses `STEERING_STATUS` from `SERVO_CAN` only and `bmwcan.py`
sends `STEERING_COMMAND` to `SERVO_CAN` only. On this harness CAN2 is not a
standalone network anyway: anything wired to it is bridged onto PT-CAN at every
boot and whenever the panda is unpowered, unless the relay path is removed first.

#### K-CAN on CAN2 (optional, off by default)

A harness without a CAN2 relay bridge makes CAN2 usable as the E9x body CAN. Two setups (user
hardware work): (a) a modified harness box (CAN2 relay pins 3/7 lifted, R7 120 ohm removed, no
120 ohm on K-CAN), or (b) a bare USB-C breakout instead of the box (no relay; CAN0/1/2 wired
directly, SBU1 resistor to GND for harness detection, KL15 via an NPN pulling SBU2 low). In both,
K_CAN_H / K_CAN_L are spliced in the driver-footwell loom and KL15 stays wired. K-CAN is 100 kbit/s fault-tolerant CAN, but the panda runs every bus at 500 kbit/s,
and a non-silent panda at the wrong rate sends error frames that can disturb body modules and set
fault codes. So bus 2 must run at 100 before K-CAN is connected.

- **Param contract.** `CanSpeedBus2Kbps` is a **catpilot** param (`/data/params/d/`, PERSISTENT,
  string), not a plugin `data/` file. Valid values: 10, 20, 50, 100, 125, 250, 500, 1000 (kbit/s);
  absent or anything else = nothing happens (stock 500). pandad reads it **once at start**, sends
  control `0xde` for bus 2 in `connect()`, and re-sends it from `send_panda_states` before the
  SILENT -> NO_OUTPUT step whenever `canState2.canSpeed` differs (an MCU reset brings the panda
  back at 500, still SILENT; no reconnect happens). It only touches bus 2; it never changes
  `set_can_fd_auto`. A change takes effect after a **reboot**.
- **Toggle.** Driving panel, **K-CAN on CAN2**, after Fault Code Scan, default OFF. ON opens a
  confirmation (button *Enable*); confirm writes `CanSpeedBus2Kbps=100`, cancel leaves it off and
  writes nothing. OFF deletes the key (never writes 500 or 0). A catpilot without the key
  (`UnknownKeyName`) simply does not show the row.
- **Relay warning.** On an **unmodified harness box** CAN2 is bridged to PT-CAN whenever the relay
  is at rest (SILENT, NO_OUTPUT, ELM327). Running bus 2 at 100 there puts error frames onto PT-CAN.
  Never enable the toggle on an unmodified box. A direct USB-C breakout has no relay and no
  bridge; the toggle is safe there once K-CAN is the only thing on CAN2.
- **Stale param.** The key is generic and persistent, the toggle only shows for a BMW with this
  plugin enabled. With the plugin disabled, on a swapped box or another car the 100 kbit/s would
  stay on a CAN2 that may be bridged to CAN0. Way back: toggle OFF before swapping, or
  `rm /data/params/d/CanSpeedBus2Kbps` and reboot.
- **Lost param.** After a fresh install or params reset with K-CAN spliced, bus 2 is back at 500
  on K-CAN. Way back: switch the toggle on again (reboot).
- **Python `Panda()` connects** set every bus to 500. `pandad.py` makes some (start-up health
  loop, `panda_ready()`); on the C3 they run without a panda reset (c3_compat removes it on tici),
  so after a warm pandad/manager restart the panda can still be non-silent. `pandad.py` therefore
  re-applies `CanSpeedBus2Kbps` to bus 2 right after each of its Python connects
  (`selfdrive/pandad/can_speed.py`); the remaining window is the one control transfer between the
  library's write and ours (about a millisecond). Param absent = no extra write. Not
  covered: any Python `Panda()` outside `pandad.py` (`tools/scripts/car/*.py`,
  `panda/board/flash.py`, `recover.py`, `panda/scripts/*`, ad-hoc `Panda()` over ssh, e.g. when
  flashing the BMW F4 firmware) sets bus 2 to 500. Do not run those with K-CAN spliced while the
  panda is non-silent.
- **Not decoded yet.** Nothing reads K-CAN frames. BMW panda safety has no forwarding, but
  `bmw_rx_hook` reads 0x193/0x200/0x1A0/0x0AA from any bus and 0x22F on bus 2, and the PSA CAN
  ignition matcher listens to 0x432 on bus 2. A 0x22F on K-CAN at start-up would also set the servo
  flag (`interface.py` looks for it on bus 2 too). Before the first engaged drive with K-CAN spliced,
  capture ~2 min with ignition on and NOT engaged and check bus 2 for those IDs; if any is
  present, a `bus == BMW_PT_CAN` filter in `bmw.h` (panda firmware) comes first.

`get_can_parsers` deliberately subscribes to **both** DCC and NCC cruise
messages (with a `nan` timeout) so a slow-to-wake ECU can't cause `canValid`
failures from an unsubscribed message accessed later.

Every other message is added lazily on its first `vl[]` access, and the
opendbc `CANParser` then **learns its rate once** (first ≥ 3 frames spanning
> 1 s) and times it out at ten periods of that guess for the rest of the drive.
Event-driven messages break this: `Status_contact_handbrake` (0x34F) is a 0.2 Hz
heartbeat plus a frame per handbrake change, and on route 501 (2026-10-25) three
change frames at ignition taught the parser 3.2 Hz → every 5 s gap timed out →
`canValid` false 38 % of the drive → `canError` → the misleadingly worded
"Unknown Vehicle Variant" alert (no-entry + immediate disable) every 5 s.
Since 2026-10-25 the slow/event-driven messages (`Status_contact_handbrake`
0.2 Hz, `SteeringButtons` 1 Hz) are declared with their nominal rate; a replay
of route 501 segment 0 through the real parser drops from 38 % invalid ticks to
startup-only. Rule: anything below ~5 Hz or sent on change gets declared.

### CarState notes (`carstate.py`)

- Speed/yaw/temps/cruise are parsed from the plugin's own `bmw_e9x_e8x.dbc`.
- **Temperatures** aren't in the stock CarState schema, so coolant and oil (and the
  servo board's temperature when a servo is fitted) are published on plugin-bus
  topic `bmw_temps` at 0.2 Hz. The driving screen shows coolant only.
- **Fuel consumption** (`bmw/fuel.py`): `EngineData` 0x1D0 `IJV_FU` is the DME's 16-bit
  injected-fuel counter (wraps about once a minute). Its DBC factor is the calibration, in uL per
  count (1.0, checked 2026-12-21 against a fill-up: 0.95-0.98 over 345 km); carstate reads the
  factor from the DBC (no constant in code; unreadable DBC -> no fuel data), recovers raw counts,
  integrates the wrapped deltas of every frame (`vl_all`) and publishes `bmw_fuel` at 2 Hz:
  `lph` (1 s window), `l100` (only >= 5 km/h), `drive_l` (since card start). A gap > 1 s re-seeds;
  a frozen source publishes nothing. The HUD shows `l100` as `6.2 L` (L/100km, capped at 99.9,
  `-- L` below 5 km/h / no data / stale > 3 s) under the coolant temperature, in a fixed-width block.
- **Last drive fuel** (`fuel_drive.py`, UI process, `ui.state_tick`): baselines `drive_l` at the
  first payload after the onroad edge (re-baselines when it drops: card restart / quick key cycle;
  never negative) and on the offroad edge appends `{'start_time', 'fuel_l'}` to
  `/data/plugins-runtime/.last_drive_fuel.json` (`{'version': 1, 'drives': [...]}`, newest last,
  last 20, atomic). Brand-neutral contract read by ui_mod's Last Drive row.
- **Resume-button repurposing** is implemented here (not in `ui_overlay.py`):
  a rising/falling-edge state machine times the hold. Long press
  (≥ `RESUME_LONG_PRESS_FRAMES` = 49 frames ≈ 500 ms) emits a
  `gapAdjustCruise` button event; a short press that began with DCC engaged sends
  `{'action': 'toggle_confirm'}` on plugin-bus topic `speedlimit_cmd_car`, which
  switches speedlimitd between its default mode and manual mode;
  a short press with DCC off (LKA or disengaged) emits `resumeCruise`.
- A **steering-angle offset** can be supplied live on plugin-bus topic
  `steer_angle_offset`; it is persisted to the plugin data dir as
  `SteerAngleOffset` and subtracted from the reported steering angle. Nothing in
  the plugins, catpilot or Connect-on-Device publishes that topic today.
- `is_metric` is auto-detected from the ratio of set-speed to vEgo the first
  time cruise is engaged above 5 m/s.

## DCC cruise-stalk control

Code: `bmw/carcontroller.py`.

openpilot has no direct set-speed channel on this car, so longitudinal
control is done by **emulating cruise-stalk (0x194) presses** — `plus1`,
`minus1`, `minus5`, `cancel` (`plus5` is never sent). The controller compares
`actuators.speed` (= planner `vTarget`, injected by `post_actuators`) against
current speed and the DCC set-speed, and issues stalk pulses:

- **Command selection** — accel side: `plus1` only; decel side: by the
  setpoint error left (see below); decel is blocked below the cruise minimum +
  buffer.
  `minus1` is a one-slot tap followed by an idle slot, never a hold (see
  *minus1 is a tap, never a hold*).
  The **accel** side is gated by `V_ERROR_DEADZONE` (~0.5 km/h) plus accel sign
  and set-speed headroom. The **decel** side is gated by the setpoint deadzone
  instead — see *The setpoint is a torque request* below.
- **Gas pedal raises the setpoint** — while engaged with the driver on the
  gas, `plus1` is sent continuously at `SINGLE_INTERVAL` and the setpoint law
  is bypassed, whatever the planner asks for. This is intended: the driver
  speeds the car up to override openpilot's setpoint, which climbs 1 km/h per
  200 ms slot for as long as the pedal is down. The law takes over again on
  release. Pinned by `TestGasPedalRaisesSetpoint`.
- **openpilot never cancels DCC for low speed** — the law's lowest setpoint is
  `min_cruise_setpoint`: 31 km/h raw, 33 on the dash, 3 above DCC's minimum of
  30. Below it the decel branch is blocked and only the driver disengages, by
  braking or stalk cancel. `cancel` is sent on an openpilot disengage and
  nowhere else. A second cancel from the original port — setpoint at DCC's
  minimum with the car under 29.4 km/h — was removed 2026-11-10: the law cannot
  put the setpoint there (route 515: lowest setpoint 31.00 km/h over 87,654
  DCC-enabled frames, condition true on none), so it could only fire on a
  setpoint the driver had stalked down to 30, which DCC now simply holds.
- **Cadence** — two frame rates. `SINGLE_INTERVAL` (50 ms, measures 20.1 Hz)
  carries every command except one: accelerating with `accel >=
  ACCEL_HOLD_THRESHOLD` uses `HOLD_INTERVAL`. That constant is 25 ms, which is
  not representable on the 10 ms control grid: `dt_tx < interval - DT_CTRL / 2`
  puts HOLD's threshold exactly on a tick, so HOLD actually transmits at
  ~20 ms — measured **48 Hz on-car, not the 40 Hz the constant implies**.
  Stock's own stalk runs 5 Hz idle, 20 Hz single, 40 Hz hold. The premise this
  started from, that DCC reads accel magnitude from press *rate*, did not
  survive measurement on the decel side: a burst is worth one step whatever
  its cadence or length (*Command selection*), and deceleration follows the
  setpoint gap (*The setpoint is a torque request*), so decel runs at SINGLE.
  On the accel side cadence has not been tested in isolation; HOLD stays there
  until an A/B drive says otherwise. The early calibration table (PLUS1+HOLD
  ≈ +0.4 m/s², PLUS5+HOLD ≈ +1.2, MINUS1 ≈ −0.6, MINUS5 ≈ −1.2) predates the
  gap model; read it as history.
- **Longitudinal delay** — `longitudinalActuatorDelay` = 0.7 s (`interface.py`)
  is the measured `aTarget` → `aEgo` lag of the whole path (route 311, 13 decel
  windows); the planner's `action_t` is this + `DT_MDL` and compensates it. The
  lag varies, 0 s inside a burst and up to ~1.9 s from a fresh start, so 0.7 is a
  conservative central value: re-measure and iterate, don't chase the worst case.

### The setpoint is a torque request, not a speed

Measured over routes 452 + 453 (25.6 engaged min, 2026-09-05), DCC's response
is a clean linear function of the setpoint gap:

```
a_ego = 0.0935 * (setpoint - vEgo)   [km/h]     n = 21952, decel side
a_ego = 0.0912 * (setpoint - vEgo)               n = 103609, accel side
```

One symmetric constant, linear out to a −11 km/h gap, saturating near
−1.4 m/s². **10.7 km/h of gap buys 1 m/s².**

DCC's own speed loop is slow — implied horizon ≈ 2.8 s against the planner's
≈ 0.8 s — so a setpoint driven to `v_target` asks for a gap 1.8–2.9× too
shallow across the entire decel range. The measured closed loop was
`a_ego = 0.611 * a_cmd`: **61% of the deceleration openpilot asked for**, with
the best `a_cmd → a_ego` correlation at a 2.0 s lag.

The old `setpoint_error < 0` gate is a **clamp, not a rate limit**. It blocked
82–92% of the time below `a_cmd` −0.9, and the setpoint reached it in a median
of **0.00 s** — so no choice of `DECEL_STEP5_THRESHOLD` or
`DECEL_HOLD_THRESHOLD` could ever buy authority; step size and cadence only
control how fast you arrive at a clamp you are already sitting on. Matched on
demand, the only times the car braked properly were `minus5` overshoots that
punched through it:

| `a_cmd` | setpoint ≈ `v_target` | setpoint < `v_target` − 2 |
|---|---|---|
| −0.6 | gap −2.6 → **−0.33** | gap −5.8 → **−0.84** |
| −0.8 | gap −3.3 → **−0.27** | gap −7.9 → **−0.95** |
| −1.05 | gap −3.4 → **−0.35** | gap −9.2 → **−0.87** |

So the decel setpoint inverts the plant instead:

```
sp_target = min(v_target, vEgo + max(accel / K_DCC, -SETPOINT_BIAS_MAX))
```

`K_DCC` is deliberately stiffer than the measured 0.0935, so every ask is
shallow of the plant and never overshoots where it is stiffer than measured.
The first cut was 0.1 (~7% shallow); **0.12** (~22% shallow) rode more
comfortably from the seat and is the setting (e0d2f2c). `SETPOINT_BIAS_MAX`
= 12 km/h caps the ask at −1.12 m/s²; above that the car under-brakes on
purpose and the driver finishes the stop.

Three things to keep straight:

- **`v_target` is not the driver's set speed.** It is `long_plan.vTarget`, the
  plan speed at `action_t` (~0.75 s ahead), and it sits close to vEgo
  (median +1.1 km/h, p10 −2.1, p90 +3.7). The driver's set speed is
  `CS.out.vCruise`. Staying under it remains the planner's job — it caps
  `v_target` at `v_cruise` — exactly as before. Since openpilot 0.11.2 the
  MPC only follows leads (a fake fast lead when there is none) and cruise is
  a separate `aTarget` candidate, so the planner also caps `v_target` at the
  speed `aTarget`'s own slope reaches over `action_t`: **`v_target` never
  implies more acceleration than `accel`**, so the accel-side gap stays where
  the cruise-obstacle MPC used to put it. On the decel side it may be a
  **destination** rather than a trajectory point — a set speed stepped below
  vEgo (stalk, speedlimitd cap) lands `v_target` there at once while `accel`
  ramps to upstream's −0.5 m/s² cruise floor, and the `min` below takes it,
  so DCC brakes at its own response to the gap, not at −0.5. With a lead
  binding, both still come from one MPC trajectory.
- **The new target is min'd against the old one**, so this law can only ever
  ask for a *deeper* setpoint than the pre-2026-09 code, never a shallower one.
- **The braking bias stays on the decel side.** Inside a braking episode the
  bias uses `min(accel, 0)`, so a positive blip while latched holds the bias
  rather than releasing it — the concordance latch is what decides to release.
  Outside one, `sp_target` is `v_target`, lifted while accelerating to the gap
  that delivers `aTarget` (0.11.2 — *The accel side inverts the plant*).
- **The decel gate has no `v_error` term.** It used to block 51% of the
  `a_cmd` −0.4..−0.3 band, because sitting near the plan's target speed is not
  a reason to ignore a planner asking for deceleration. The setpoint deadzone
  replaces it: it asks whether a whole step of setpoint is worth moving, and
  is what keeps a noisy `accel` from churning commands.

**Hold offset for small asks** (2026-11-13)**.** A setpoint at vEgo is not a zero
ask: DCC already brakes about −0.12 m/s² there (`DCC_HOLD_OFFSET_KMH` = 1.17
below the zero-accel gap). Aimed at vEgo, a near-zero braking ask therefore got
more braking than requested, and the error reopened the gate. Route 53a seg
50–52: the accel side rises 88 → 91 (plus1 lands on the next integer above the
target), braking latches on a vTarget dip, the target `min(vT, v + aT/K_DCC)` ≈
88 ignores the offset, the 91 − 88 = 3.0 error opens the Schmitt gate and
minus5 snaps back to 88, every 4–5 s (48 flips in 3 min; 0.7–2.4 flips/min
elsewhere). The braking target now adds `hold_offset_kmh(accel)` =
`DCC_HOLD_OFFSET_KMH × max(0, 1 − |min(accel, 0)| / HOLD_OFFSET_FADE)`,
`HOLD_OFFSET_FADE` = 0.3 m/s²: +1.0 km/h at −0.04, +0.78 at −0.1, nothing at
−0.3 and deeper. Bounded at +1.17 km/h, continuous, only asks shallower than
−0.3; by the plant fit the delivered decel stays at or above the ask. At −0.04
the 91 − 88 error becomes ~2 km/h, under the 3 km/h gate. (A closed-loop model
ranks this −14 / −52 / −26 % reversals/min at grade 0.1 / 0.2 / 0.3, 12 seeds; weakest
on near-flat roads; on-car numbers decide.)

**Restore.** The bias is a debt — a setpoint left low keeps braking, because
the plant is symmetric. As demand releases, `sp_target` rises back to
`v_target` on its own and a third branch walks the setpoint after it with
`plus1` at `SINGLE`. That keeps the setpoint ≤1–2 km/h above vEgo, so the
restore transient is **≤0.19 m/s²**, and costs 1.0 s at the p90 debt of
5.2 km/h (3.2 s at the worst observed 16.0). `plus5` would repay in 0.2 s but
park the setpoint ~12 km/h high on the way — a +1.1 m/s² lurch. This covers
the 96% of decel episodes that end normally; exits that stop us commanding
entirely (disengage, brake) are the debt ledger's job.

### The loop is blind for 200 ms

`0x193` reports the setpoint back at only **~5 Hz** (measured median gap
0.199 s / 0.131 s). That is the observation quantum: we command blind for up to
200 ms. It is **not** a limit on how fast DCC moves the setpoint, and it is not
SZL's 200 ms idle transmit period either — three unrelated 5 Hz clocks, easily
and wrongly collapsed into one.

Measured per command, over routes 452 / 453 / 44b:

| command | how DCC treats it | rate | blind-window commit |
|---|---|---|---|
| `minus1` | integrates **asserted duration** — R² 0.82 on held seconds vs 0.73 on frames sent, and rising edges explain only 0.20, so it is level-triggered and toggling gains nothing | ~4.6 km/h/s, flat across TX rate (4.76 steps/s at 15–25 Hz, 4.10 at 38–60 Hz) | 0.9 km/h = **0.09 m/s²** |
| `minus5` | accepted per frame, ~67% | up to 137 km/h/s at HOLD | 6.7 km/h = **0.63 m/s²** |

Simulating each option's slew limit against the real `a_cmd` traces:

| | delivered / demanded | sustains | builds a 9.1 km/h gap |
|---|---|---|---|
| old clamped law | 61% | — | — |
| **minus1 only** | **68%** | 1.28 m/s² | 2.0 s |
| minus1 + minus5 | 78% | 9.17 m/s² | 0.3 s |

So **the binding constraint is now setpoint slew, not the clamp.** Removing the
clamp moves 61% → 68%, not to the ~93% the static gain suggests; that figure
assumed the setpoint could *reach* `sp_target`, and it cannot.

`minus5` buys transient response, not ceiling — minus1 alone already sustains
1.28 m/s², above `SETPOINT_BIAS_MAX`'s 1.12. It was parked here for its
blind-window exposure and came back once its landing point was found to be
computable (see *±1 is a step; ±5 snaps to a grid* below), which removes the overshoot.

Decel cadence is `SINGLE`. DCC's minus1 step rate does not track our frame
rate and yield is per burst, so HOLD would only double the frames on the 0x194
counter-overwrite axis.

### Route history

| route | law | gain | flips/min | tx/min | med gap | driver brakes/min |
|---|---|---|---|---|---|---|
| 452/453 | pre-bias | 69–71% | 4.3–4.8 | 212–308 | −1.9 | 0.22–0.25 |
| 454 | bias, bare sign test | **50%** | **19.3** | 724 | −1.9 | 0.20 |
| 455 | + concordance gate, per-slot selection | 67% | 13.0 | 420 | **−3.5** | **0.11** |
| 459 | deadzone 3 both ways, step5 at 5 | 87% | 6.9 | 267 | −2.7 | 0.19 |
| 45a | (same, 7.0 min) | 65% | 7.8 | 212 | −2.7 | 0.43 |
| 45b | + Schmitt trigger, floor 35→31 | 66% | 9.6 | 380 | −3.2 | 0.23 |

### ⚠ This table cannot resolve differences between drives

Measured on 455/459/45b by splitting each drive into sixths, with the law
constant by construction inside each drive:

| column | within-drive spread | largest between-drive difference |
|---|---|---|
| gain | **50–107%** (45b alone) | 21 pts |
| flips/min | 4.4 – 7.4 | 2.7 |
| tx/min | 97 – 195 | 113 |
| driver brakes/min | 0.5 – 0.9 | 0.2 |

**Every column's noise exceeds the effect being read off it.** These are
whole-drive aggregates over different roads and traffic, and the decel-episode
mix dominates them. 459's 87% is not the law being better than 455's 67% or
45b's 66% — it is one drive. In the 50–80 km/h band, where the setpoint floor
cannot matter, the three read 66 / 92 / 64%: 459 is simply the outlier.

This was over-read once already: 459's 87% was cited as evidence that the 3
km/h deadzone "costs no delivered decel". That conclusion was unfounded. The
deadzone consolidation may still be right, but this table is not what shows it.

**Use conditioned counts instead** — a fraction measured only where the
mechanism can act, on a large sample. Those do resolve, e.g. the hold-band
commanding fraction and the release attribution below. To compare two laws on
delivered decel, they need to run on the *same* road: an A/B param toggled
within one drive, not two drives compared.

The brake-rate difference between these drives is not resolvable either (see above), but
the events are still worth walking one by one, because `a_cmd` alone does not
say what the planner wanted.

`a_cmd` is `actuators.accel`, and with `longActive` it is **exactly**
`longitudinalPlan.aTarget` (r = 1.0000, rms difference 0.0024 m/s² over four
segments of 459). LongControl's PID is pass-through here; the feedforward is
the whole output. So `a_cmd` is the planner's ask, not a filtered version of
it — but `aTarget` is `2·(v_target(0.75 s) − v_now)/0.75 − a_now`, which
**subtracts the plan's current acceleration**. `aTarget ≈ 0` therefore means
"what the car is doing now is right", not "no demand". Reading it as the latter
under-describes an active acceleration.

Walking 459's five brake events with `hasLead`, `leadsV3` and `vTarget`:

| event | v | what the plan was doing | reading |
|---|---|---|---|
| t=152 | 38 | `hasLead` false (lead prob 0.01), vTarget 33 → 41, aEgo +0.82, set speed 105 | e2e accelerating out of a slow zone with nothing ahead; driver disagreed |
| t=707 | 47 | lead prob 0.82–0.98 at 48–66 m reporting **46–53 km/h**, vTarget 46 → 52 | following a lead the model saw pulling away; range noisy ±8 m |
| t=902 | 77 | lead prob 0.99 closing **82 → 55 m in 5 s**, aTarget only −0.40 | **planner under-braked** into a slowly closing lead |
| t=1529 | 37 | aTarget −1.81, a_ego −1.61 | law delivered 89% of demand |
| t=2148 | 35 | aTarget −1.00, gap +0.2 | 35 km/h setpoint floor |

All three of the first group ran with `longitudinalPlanSource = e2e`, so the e2e
model's `desiredAcceleration` was binding (`min(e2e, mpc)` under experimental
mode). Only t=152 is a driver-preference brake; t=707 is lead-tracking noise
and t=902 is genuine planner under-reaction. **None are command-selection
failures** — the setpoint law delivered what `aTarget` asked in every case.

The consequence for method: driver-brake rate is an outcome measure for the
whole stack, not for this law, and it moves with the planner. Judge the law by
what it controls — delivered decel against `aTarget`, and the brake events
where `aTarget` was actually deep.

On the same reading, 45a's three brakes were **all** at 36–38 km/h with the
setpoint already on the floor: that floor is the dominant unhandled case here,
not command selection.

### Concordance gate — two estimates must agree

Route 454 drove the bias off a bare `accel < 0` sign test and it chattered. The
setpoint changed direction **19.3 times a minute** against the old law's 4.6,
burned 2.75× the bus (724 vs 263 TX/min), and delivered **less** deceleration —
50% of demand against the old law's 69% — because minus1 and plus1 bursts
cancelled each other, 640 against 810 in half an hour. `a_cmd` crosses zero
22 times a minute, and every crossing swapped the target between `vEgo + bias`
and `v_target`.

Two estimates of the same intent are available, with largely independent noise:

| signal | what it is | noise vs a 2 s centred mean of `a_cmd` |
|---|---|---|
| `accel` | `actuators.accel`, which *is* `longitudinalPlan.aTarget` | **0.046 m/s²** |
| `dv_target` | the raw plan's `vTarget` over `DV_WINDOW` | 0.221 m/s² as an accel |

They disagree in sign on **18.8%** of samples yet agree ~100% once
`accel < −0.3`: they diverge where the noise is and converge where the demand
is real. The rule needs no thresholds:

```
both negative  -> brake
both positive  -> accelerate
disagreement   -> hold whatever state we are in
```

The hysteresis falls out of the disagreement region, which is exactly the band
where the noise lives — so it is self-sizing rather than tuned. Modelled on
454: flips **18.6 → 8.9/min**, commanding 1658 → 1487 moves/min, gain 61% →
57% of demand, unwanted braking −0.002 m/s².

Before a full `DV_WINDOW` of history exists there is no second estimate, and
the same rule covers it: **hold**. It is tempting to fall back to `accel`
alone, but that is precisely the bare sign test 454 was driven on, reinstated
for the first 300 ms of every engagement. Holding costs nothing — the latch and
the history are cleared together when `CC.enabled` drops, so the state held is
always not-braking, i.e. 300 ms of the old clamped behaviour.

**A `vTarget` below the car also agrees** (0.11.2). Over the speed target
catpilot's `vTarget` is capped flat at `v_cruise`, so its trend never falls and
the latch never closed: the bench held +2 km/h over `vCruiseOut` for 14 s on
518 with `aTarget` −0.5, the setpoint sitting at vEgo + 1.3 (zero accel).
`accel < 0` with `vTarget` more than `BRAKE_LATCH_BELOW_KMH` (1 km/h) under
vEgo latches braking too. It is a level, not a trend, so it is a genuine
second estimate; on the old clamped accel side it changed nothing measurable
(flips 12.8 → 12.8/min), and with the accel inversion it takes overspeed past
`vCruiseOut` 28.8 → 21.3 s.

**The wider deadzone does not make this redundant** — the question was asked
after route 459 and measured on 459 + 45a. The two act at different points: the
gate decides *which target* the setpoint chases, the deadzone decides whether
the current gap is worth a step. Replaying 459's recorded `a_cmd` and `vTarget`
through the shipped decision rule, deleting the gate takes braking-state
toggles from 7.4/min to **20.2/min** and, at the slot level, from 679 brake
commands to 1129 — minus5 alone doubles, 110 → 235. The extra commands come
from `a_cmd` noise dips that `vTarget`'s own slope contradicts, and the deadzone
cannot absorb them because they move the target rather than the error. The gate
stays.

The plan's trend is **only** the concordance check, and only its **sign** is
ever read, so the code carries the raw `vTarget` delta and does not divide it
into an acceleration: `DV_WINDOW` is a positive constant and divides out of
every comparison. The noise figure above is quoted as an accel purely to be
comparable with `accel`'s.

**`DV_WINDOW` (0.30 s, 6 modelV2 frames) is not a tuning knob** — it is the
deque length and nothing more. Swept 0.2 → 1.0 s on 459 + 45a: braking-state
toggles move 7.8 → 6.2/min and setpoint flips do not move at all, while p90
latch lag grows 0.15 → 0.81 s and 45a's restore commands rise 28 → 76. Longer
is not better; don't sweep it again.

Windowless alternatives were measured and all lose:

- `vTarget − setpoint` and `vTarget − vEgo` buy their quiet by not braking —
  19 to 61 of 459's 64 decel episodes unserved. `vTarget − vEgo` is also
  `v_error`, whose defect is below.
- The plan's own forward slope, `speeds[k] − speeds[0]`, is a real signal
  (corr 0.82 with `accel` against `dv_target`'s 0.75, so not collinear), but
  over 459's full 73 episodes it is worse everywhere that counts: braking
  commands 551 → 480..528, restore commands 100 → 168..208, and 3 to 6
  episodes missed against zero. Setpoint flips do **not** improve (1.4–1.6/min
  for every variant); an apparent halving on an 8-segment sample did not
  survive the full route. Only braking-state toggles fall, and toggles are an
  intermediate quantity, not an objective. It would also need
  `longitudinalPlan.speeds` plumbed through the hook boundary — `register.py`
  injects only `actuators.speed` and `.accel`.

The bias magnitude stays raw `accel`. Using `min(accel, dv/DV_WINDOW)` for the
magnitude simulates better still (75% of demand against 57%) but that is a
deliberate brake-to-the-more-pessimistic-estimate policy rather than noise
rejection, and is deliberately not taken — it is also the one thing the
division would be needed for.

Two things that do **not** work, both tried on 454's trace:

- **A `v_error` deadband or concordance.** `v_error = vTarget − vEgo` carries
  our own braking back through vEgo, so gating decel on it is negative feedback
  on the quantity being sustained: gain goes to **−83%** even with a zero
  deadband, and the gap turns positive. It was safe under the old law only
  because the setpoint tracked `v_target` there, making `v_error` the genuine
  control error.
- **Filtering `a_cmd`.** The trouble is not fast noise — `a_cmd`'s residual
  against a 0.2 s low-pass is sd 0.037. It is the planner's own oscillation at
  0.1–0.3 m/s² over 0.5–2 s, which sits below any sensible filter corner, so a
  low-pass removes signal before it removes the wander (tau 1.0 s: flips 8.1
  but gain down to 49%).

### Command selection — one decision per SZL slot

What a burst is worth is set **per burst**: neither cadence nor hold length
moves it. A `minus1` burst drops the setpoint exactly 1 km/h. A `minus5` burst
snaps it to the grid — see "±1 is a step; ±5 snaps to a grid" below, which
supersedes the fixed-yield model this section originally described.

```
err  = (setpoint_observed - sp_target) - setpoint_pending      [km/h]
land = minus5_landing_kmh(setpoint_observed - setpoint_pending)
drop = (setpoint_observed - setpoint_pending) - land

if   STEP5_MIN_USEFUL_KMH <= drop <= err:  minus5    # lands at/above target
elif err >= active_deadzone:               minus1    # deadzone is the Schmitt band
else (err <= -SETPOINT_DEADZONE):          plus1 via the restore branch
```

decided once per 200 ms slot and held for the rest of it, because an assertion
under 0.06 s produced no step 80% of the time while 0.10–0.15 s produced one
99% of the time.

The sections below refine this rule: `minus1` is a one-slot tap followed by an
idle slot, `minus5` is released after one or two frames, and on a hard ask
`minus5` may land up to the deadzone past the target.

**The step keys on the setpoint error, not on `accel`.** Under the old clamped
setpoint the two were nearly the same question, because the setpoint could
never get further from `v_target` than the plan already was. This law breaks
that: the setpoint can already be deep (nothing to do) while demand is large,
or sitting high (10 km/h to go) while demand is mild. Measured against what the
setpoint actually had to move, the accel-keyed rule agreed only 35.7% of the
time and was too timid in 64.1% of cases — minus1 where ≥ 3 km/h was needed —
against 0.2% the other way. It also costs duty, which is the counter-overwrite
exposure: 7.88 presses to close the gap accel-keyed against 2.41 error-keyed.

**`setpoint_pending` is load-bearing.** 0x193 reports the setpoint back at ~5 Hz
and DCC's first step lands ~0.13 s after a burst starts, so without discounting
what is already asked for, a 10 km/h error draws `minus5` in two consecutive
slots and overshoots by a whole yield — measured in the bench as the setpoint
running to 54 km/h instead of 64 against a 74 km/h floor. `PENDING_TIMEOUT`
clears it after 0.5 s regardless: a DCC that has stopped acting on us never
changes the reading, so pending would never clear and the law would fall silent
for good. 0.5 s is 2–3 report periods — anything sent has either landed or
been lost by then.

Closed-loop bench over 53 real episodes from 452/453/454 — planner surrogate,
measured plant, 5 Hz observation — validated by `minus1`-only reproducing the
50% of demand actually measured on route 454:

| law | delivered | median overshoot |
|---|---|---|
| `minus1` only | 50% | 1.6 km/h (0.15 m/s²) |
| `minus5` at err ≥ 5 | **68%** | 3.5 km/h (0.33 m/s²) |
| `minus5` at err ≥ 8 | 58% | 1.7 km/h (0.16) |
| `minus5` at err ≥ 10 | 54% | 1.6 km/h (0.15) |

That table is **superseded**. It swept a threshold against an assumed fixed
yield, and there is no fixed yield: the landing test replaced the threshold
entirely, so minus5 is overshoot-free without trading away the authority the
`err ≥ 10` row was paying. Kept only to record that the sweep was done.

minus5 does remain the jerkiest thing the controller does — peak |d a_ego/dt|
in the 0.7 s after a burst was **3.49 m/s³** median and **6.55** at p90 on
route 455, against minus1's 2.08/3.90, plus1's 1.86/3.82 and a 0.71 baseline.
(Treat those as indicative: on 100 Hz `a_ego` a peak-of-window statistic is
noise-dominated — the quiet baseline measures 8 m/s³ on the same routes.)

It is binary rather than a dial: `err` rarely exceeds 8 km/h once minus1 is
keeping up, so 8 and 10 both amount to switching minus5 off (bench 54% and 51%
of demand, against 68% at a threshold of 5, and 48% with minus5 gone). Rate
limiting instead was measured and does nothing — minus5 already fires about once
a minute, so a minimum gap of up to 3 s never binds. The cost is real: **68% →
51%**, below the 69% the pre-bias law measured. Judge it on the next drive by
the driver-brake rate, not this gain.

**One deadzone gates both directions** (`SETPOINT_DEADZONE` = 3 km/h). It is
the whole answer to setpoint flipping, and the flipping is *not* the
concordance latch's doing — a minimum dwell in the braking state changed
nothing at all (68% / 7.3 bench flips at every value from 0.3 to 2.0 s).

What flips is `sp_target` **breathing inside a stable braking state**. It is
`vEgo + accel/K_DCC`, so `a_cmd` wandering from −0.6 to −0.2 — ordinary noise,
no state change — walks the target 4 km/h. A narrow band chases every one of
those: route 455 ran 1 km/h down / 3 up and fired 769 plus1 bursts against 559
minus1.

Route 459 runs 3 both ways and reads **6.9 flips/min** against 455's 13.0 —
but see the route-table warning: flips/min varies by 4.4–7.4 *within* a single
drive, so that difference is not resolved, and the 67% → 87% gain originally
cited beside it is drive-to-drive noise. What the band costs is speed-return
tracking, since every wander it absorbs is a restore not made. It was briefly asymmetric; symmetric is simpler and better
measured, so there is one constant. The reason to keep them separable if this
is revisited: coming down is a response, going back up is a release.

#### Hard asks let minus5 land within the deadzone

Route 547 (against 545/546): at aTarget below about -1.0 the setpoint did not
get as deep as the decel law asks. The braking latch was set on every hard-ask
tick and the remaining error was at least 3 km/h on most of them, yet the
minus5 guard (`drop <= err`) blocked on 58-71 % of those ticks. minus1 taps
slew the setpoint 2-3 km/h/s (tap cap), about as fast as the car slows
(2.5-4 km/h/s), so the gap freezes short of the target, and the 10 km/h grid
makes minus5's drop exceed the error. The plant is not the limit: delivered
decel keeps following the gap down to about -14 km/h (-1.34..-1.40 m/s²).

Rule A, while `setpoint_braking` and `accel <= MINUS5_HARD_ASK` (-0.8): minus5
also fires when

```
err >= SETPOINT_DEADZONE
STEP5_MIN_USEFUL_KMH <= drop <= err + SETPOINT_DEADZONE
land >= min_cruise_setpoint
land >= vEgo - (SETPOINT_BIAS_MAX + SETPOINT_DEADZONE)      # depth cap, 15 km/h
```

`err` is the remaining error after pending, so the rule never fires in the
idle slot after a tap or with a tap in flight closing the error. Shallower asks
keep the old guard; at -0.8..-0.6 most ticks already sit inside the deadzone
and that band is unchanged.

**It cannot trip restore at the decision instant.** The landing is at most `SETPOINT_DEADZONE` below
the current target, and restore sends plus1 only at `setpoint_error >
SETPOINT_DEADZONE`. While the car slows the target falls, so the overshoot
shrinks. If the planner eases off, the target rises and restore follows the
new ask: a real ask change, not a law loop.

**Bench (2026-11-19, Director gate 2 approved with stated deviations).** A
replay bench drove the real `CarController.update` over 545/546/547. It failed
its absolute validation gate by small margins (shallow-bin delivery optimistic
by 0.10-0.14), so only base-vs-rule deltas were judged, under the spec plant
and a refit (K 0.095, offset 0.9, the headline), with and without a planner
surrogate. Delivered/asked at -1.5..-1.0: 0.64-0.75 -> 0.77-0.89; median time
to -0.6 m/s²: 0.43-0.67 -> 0.17-0.36 s; worst over-brake while aT <= -0.8:
-0.32 m/s²; tail and guard-band delivery unchanged. At -0.8 two approved guards
fail under the surrogate: plus1 within 2 s of a minus5 (rule-fired minus5 draw
one in 3-10 of 25-31 cases, base hard-ask minus5 0 of 14-21) and guard-band
flips (0.18 -> 0.34/min). -1.0 meets both. -0.8 kept by the user for onset (547
cut-in asked -0.97). On-car abort: more than about a third of rule-fired minus5
followed by plus1 within 2 s -> step back to -1.0.

**Depth cap.** The landing stays within 15 km/h of the car, one km/h past the
measured plant data where it saturates near -1.4 m/s². Worst case at -1.0
(target gap -8.3): landing about -11.3, roughly 1.15x the ask, decaying as the
car slows.

**What it does not do.** Floor-bound events (landing under
`min_cruise_setpoint`, e.g. 547 t=1931 at 40 km/h) are blocked by the floor as
before, and asks beyond the plant's -1.4 m/s² ceiling are untouched.

### ±1 is a step; ±5 snaps to a grid

Measured over 454/455/459/45b, isolated bursts only, setpoint read off 0x193:

| | behaviour | yield |
|---|---|---|
| minus1 | **step** — 1.0 km/h flat for any burst 60–300 ms (n=104), repeats only past 300 ms | deterministic, 1 km/h |
| minus5 | **snap** — setpoint jumps to the next multiple of 10 strictly below | deterministic, **1–10 km/h** |
| plus5 | **snap** — the same rule mirrored, next multiple of 10 strictly above | deterministic, **1–10 km/h** |

```
minus5:  land = 10 * floor((setpoint + PHASE - 1) / 10) - PHASE
plus5:   land = 10 * (floor((setpoint + PHASE) / 10) + 1) - PHASE
```

`STEP5_GRID_PHASE` = 2 km/h places the grid in `cruiseState.speed`'s own units:
every measured landing sits at `speed ≡ 8 (mod 10)`. It is **not**
`CruiseSettings.CLUSTER_OFFSET`, even though both are 2 today — that one is
cosmetic (`vEgoCluster`, `speedCluster`), while this one decides where the
landings are and carries the overshoot guard. Retuning the
display must not silently move the control grid, so a test pins them apart.

Exact on **54 of 54** minus5 landings and **32 of 32** plus5 landings. Some
measured pairs:

```
minus5   71 → 70    77 → 70    55 → 50    101 → 100
         70 → 60    68 → 60    94 → 90     60 →  50

plus5    49 → 50    59 → 60    67 → 70     35 →  40
         50 → 60    60 → 70    70 → 80     41 →  50
```

Note 49 → 50 against 50 → 60: one km/h of starting position changes the gain by
a factor of ten, from the same command.

So the drop is decided entirely by where the setpoint already sits: from 71 you
get 1 km/h, from 70 you get 10, from the same command. Observed drops were
near-uniform across 1–10, which is why every attempt to calibrate a single
`MINUS5_YIELD_KMH` landed on a different number — 10, then 8, then a measured
median of 6. **There was never a constant to find.** An earlier note here
explained the scatter as a ramp running until DCC observed the release, timed
by SZL phase; that was wrong.

### minus5 is released after frame 1 unless it went out just before SZL's tick

One press is all minus5 needs, and holding it longer makes DCC auto-repeat into
a **second** grid step. Route 45c, first drive with the landing logic:

| outcome of a minus5 burst | n |
|---|---|
| settled on one grid step, as designed | 23 |
| ran **two** grid steps | **7** |
| settle window contaminated by following minus1s | 8 |

The two-step cases are confirmed from the raw stream, not inferred:

```
83 → 82 → 80 → 70    minus5 ×4 over 150 ms, our plus1 only from +200 ms
84 → 83 → 80 → 70    minus5 ×5 over 149 ms, our plus1 only from +199 ms
```

The setpoint reaches the predicted grid point and keeps going, before anything
else we send. Against `sp_target` of 75.7 and 77.9, landing on 70 overshoots by
5.7 and 7.9 km/h — a median 7.5 across the seven, about **0.7 m/s² of
deceleration nobody asked for**. Note the setpoint also steps *through*
intermediate values rather than jumping, so a single 5 Hz sample taken just
after the burst reads a transient, not the landing. Measuring this needs the
settled value.

By burst length on that route:

| frames asserted | one step | two steps |
|---|---|---|
| 1–2 | **8** | **0** |
| 3 | 4 | 1 |
| 4 | 4 | **4** |
| 5 | 11 | 2 |
| ≥6 | 3 | 0 |

So minus5 is asserted for at most `MINUS5_ASSERT_FRAMES` = 2 and released,
instead of holding the rest of the slot (the phase gate below decides 1 or 2). **minus1 still holds its slot**: it steps by 1
and has nowhere to run to, and the reason for holding — a sub-0.06 s assertion
produced no step 80% of the time — was measured for minus1 under the old law.

Route 45f confirmed it: **0 of 54** bursts double-stepped, against 7 of 38, and
no landing overshot `sp_target` (min −0.4, median +1.9 km/h).

**Frame 2 is only for the pre-tick class (2026-11-13).** With two frames at
SINGLE cadence, SZL's 5 Hz idle frame can land between ours on F-CAN
(`[O5 Z. O5]`), and DCC reads press, release, press: two grid steps, ~1 s of
−0.9..−1.1 m/s² against asks of −0.15..−0.3 (route 53a, 5 cases, one followed
by a snap-up). Measured on routes 531, 532, 534–53a (418 one/two-frame groups):

| | n |
|---|---|
| groups whose 0x193 readback moved within 75 ms of frame 1 (before frame 2 can act) | **397** of 418 |
| frame 1 alone, from idle, outside the pre-tick window, where the readback shows frame 1 acted | **277 of 277** landed |
| pre-tick class (frame 1 ≤ 25 ms before SZL's tick) | 41: frame 1 alone stepped 7, frame 2 was needed in 10, 5 no step, 19 undecidable, 1 two-step |
| two-step groups | 10 (9 split + 1), all with SZL's idle frame between our two frames |

So frame 1 is what DCC acts on, and frame 2 only helps where frame 1 can be
lost to SZL's tick. The anchor predicts that tick well (period p50 199.8 ms,
next-tick error p1/p50/p99 −10.8 / −0.2 / +0.9 ms over 19705 ticks, 53a). When
frame 1 of a minus5 decision is transmitted the law computes the time to the
next tick with `cruise_cmd`'s own arithmetic (`slot_period −
(now − anchor) % slot_period`) and sets the decision's frame budget: **2 if
that is ≤ `MINUS5_PRETICK_S` = 25 ms** (mid-cycle on the 10 ms control grid) or
the anchor is older than `MINUS5_ANCHOR_MAX_AGE_S` = 3.0 s (stale; measured
age at minus5 decisions p95 0.64 s, max 2.3 s), **else 1**. A stale anchor
reproduces the old behaviour, so a failed prediction can only fall back to it.
The budget is per decision and resets with the slot; `cruise_cmd`, the
counters, the lead window, the trailing overwrite and the handoff latch are
untouched. Expected: two-step groups 10 → 0 of 418 (controller anchor-rule
replay). Cost: 2 groups where frame 2 very likely did the work now get one
frame (536 seg 1 at 38.8 ms, 53a seg 35 at 28.7 ms predicted), plus 10
undecidable groups at a predicted 29-40 ms whose frame 2 followed 19-31 ms after
frame 1; so no-step may rise by +0.5 to +2.9 points (2-12 of 418) over today's
~2.6 %. The next drives decide it, split by predicted time-to-tick. Not covered by this: minus5 sent straight after another command with
no idle slot between failed 6 of 68 regardless of frame count (a separate
class). The earlier "72 of 72 single-frame groups landed" was selection (68
were single because the readback had already closed the gate) and is not used.

**Count frames, not seconds.** A 0.06 s window was tried first and 45f showed
why it is the wrong unit: the cadence pin only transmits once the interval has
elapsed, so a slot decision landing just after a transmission got a single
frame out of that window. 24 of 54 bursts came out at 1 frame, and the share
that moved the setpoint *not at all* rose 5% → 11%. Two frames was then what was
measured never to double-step; the phase gate above (2026-11-13) keeps two only
where those single-frame misses come from, the pre-tick class.

**A released slot is never resumed (2026-11-11).** Route 535: `minus5` frame 1
at 11.341 landed (setpoint 52 → 48 at 11.390), the error fell inside the hold
deadzone, the trailing overwrite sent idle at 11.391 and 11.431, and the gate
reopened at 11.482 inside the same 200 ms slot. `slot_cmd` was still `minus5`
with one frame sent, so a "second frame" went out; DCC read it as a **new**
press (48 → 38), ended 12.7 km/h under the car and braked at −1.85 m/s² against
−0.4 asked. The rule now enforced: once the slot's command has had a frame
out, any other frame `cruise_cmd` transmits clears `slot_cmd`, so a released
command is not resumed in that slot (minus1 included); `slot_decided_ns` is
kept, and the next decision still waits for the slot to expire. Idle frames
*ahead* of the command's first frame do not count: after plus1 at HOLD cadence
the trailing overwrite runs every 25 ms and the first decel frame waits for the
lead window, so cancelling there would starve braking. The route 534 seg 7
+36.8 s case (two consecutive `minus5` frames with a single SZL idle frame
between them, 50 → 48 → 38) is the same split-pair class and is closed by the
phase gate above: outside the pre-tick window there is no second frame.

### minus1 is a tap, never a hold

A held `minus1` can cost the whole braking episode's setpoint. Out of a hold
DCC sometimes resets a deep setpoint straight to ≈ vEgo with no plus frame
sent — a **snap-up**. Braking drops ~0.5 m/s² within 0.6 s and the law
re-brakes by 0.85 s, which is the ~1 Hz brake pulse felt in lead braking
(routes 515–52c, ~0.2 per engaged minute, present on 0.11.1 as well).

It keys on how long the lever has been held, not on the gap or on elapsed
time (non-snapping episodes sat 3–5 s at a gap ≤ −5 km/h). Over 2483
`minus1`-only readback steps on eight routes:

| `minus1` run before the step | deep-gap (≤ −3 km/h) steps | snap-ups |
|---|---|---|
| < 0.4 s | 248 | **0** |
| ≥ 0.4 s | — | 9–18% per step |

A leaked SZL idle frame inside a hold doubles the rate (18% vs 7%, p ≈ 0.02):
DCC seems to read a release out of hold mode as "store the current speed",
which is invisible at a shallow gap and a brake dropout at a deep one.

So `minus1` asserts for at most `MINUS1_MAX_SLOTS` (1) slot, then one idle slot
releases the lever before the next tap. `minus5` is unaffected: it is already
released after one or two frames. A tap yields ~1–1.3 km/h (isolated runs, n = 1287,
3% zero), against ~3–4 km/h/s held — the "toggling gains nothing" row above
measured rate against TX cadence inside a hold, not hold against tap. Two slots
(~0.35–0.4 s) sits on the threshold and is rejected.

Closed-loop bench (518 / 52c / 529 / 51b × 3 seeds, the plant refit plus a
tap/hold lever model validated at 0.14–0.29 snap-ups/min sim vs 0.00–0.26
recorded):

| law | snap-ups/min | delivered | jerk p90 | `minus1` frames/min | decel at aT < −0.9 |
|---|---|---|---|---|---|
| held `minus1` | 0.23–0.37 | 0.73–0.76 | 0.43–0.47 | 83–85 | −0.70..−0.76 |
| **1 slot on / 1 off** | **0.00** | 0.75 | 0.35 | 57 | −0.79 |
| 2 on / 1 off | 0.00–0.19 | 0.76–0.78 | 0.35–0.38 | 65 | −0.78..−0.82 |

The zero is by construction of the 0.4 s rule the lever model encodes; the
field data (0 of 248) is what supports it. On-car check: snap-ups, delivered
decel, the 0x194 +1 rate.

### ±5 needs no threshold

Because the landing point is computable, the overshoot guard is exact rather
than statistical. `STEP5_MIN_USEFUL_KMH` = 2: a smaller drop is `minus1`'s job
anyway.

```python
land = minus5_landing_kmh(setpoint - pending)
if STEP5_MIN_USEFUL_KMH <= (setpoint - pending) - land <= err:
    use minus5          # lands at or above the target, by construction
```

`DECEL_STEP5_KMH` and `MINUS5_YIELD_KMH` are both gone. A drop larger than the
remaining error is no longer sent, except on a hard ask (`accel` ≤
`MINUS5_HARD_ASK`), where it may exceed the error by up to `SETPOINT_DEADZONE`
(*Hard asks let minus5 land within the deadzone*). So the route-45b cut-in — error
5.6 km/h, setpoint 77 → 68 against a target of 70.8 — is unreachable. And
minus5 becomes usable in cases a threshold rejected: 6 km/h of error from a
setpoint of 76 lands precisely on 70.

`setpoint_pending` is credited the real drop, so the discount for what is in
flight is exact too. Booking a constant would understate the remaining error on
a small drop (silencing the law) and overstate it on a large one (a second
burst too early).

The floor guard is now the landing point rather than a headroom margin: minus5
is used only if `land` is at or above `min_cruise_setpoint`.

**plus5 is not sent (removed 2026-11-10).** It had the same guard mirrored,
offered above `ACCEL_STEP5_THRESHOLD` (0.6 m/s²), and fired rarely: 7 bursts in
26 min on route 45b, none on 45c. DCC's acceleration is capped near +0.5 m/s²,
reached at a ~6 km/h gap, and `plus1` builds that gap at 1 km/h per 200 ms
slot, so the snap bought only the first second. Closed loop on the plant model
(`a = 0.107·(sp − v − 1.17)`, cap +0.5, no engine lag), for a +1.0 m/s² ask
from ten grid positions:

| | with plus5 | plus1 only |
|---|---|---|
| time to 0.4 m/s² | 0.33 s where the landing fit, else 1.14 s | 1.14 s |
| accel 1 s / 2 s after the ask | 0.46 / 0.50 | 0.37 / 0.50 |
| speed gained in 7 s | 11.8 km/h | 11.2 km/h |

What it removes is a setpoint jump of up to 10 km/h whose size depended on grid
position rather than on demand, and the `plus5_landing_kmh` /
`ACCEL_STEP5_THRESHOLD` machinery. The grid rule above stays as a record of the
car. Open-loop differential against the previous build (40 seeds × 12,000
ticks, synthetic inputs): 665 frames went from `plus5` to `plus1` on the same
tick with the same counter, nothing else changed. On-car check: pull-away when
a lead clears or the limit rises is no slower than about a second.

### Only the decel side inverts the plant

*0.11.1 history — on 0.11.2 the accel side inverts too, see the next section; its `max` keeps this section's lesson.*

`min(v_target, v_ego + ask)` looks symmetric and is not. Braking, the ask is
*deeper* than `v_target`, so the min picks it and **adds** authority.
Accelerating, the ask is *shallower*, so the same min picks it and **removes**
authority.

The setpoint's job also differs between the two. Braking, the gap **is** the
effort — DCC's deceleration is proportional to it. Accelerating, the setpoint
is the **destination**, and the car cannot reach `v_target` unless the setpoint
does.

It was tried symmetric anyway (3acdc35) and route 45c measured the cost:

| | 45b (asymmetric) | 45c (symmetric) |
|---|---|---|
| accel cap is the binding term | 70% of samples | **88%** |
| gap the setpoint may chase (median) | 2.6 → 0.7 km/h | **6.2 → 0.9 km/h** |
| implied steady accel | 0.23 → 0.07 m/s² | **0.57 → 0.08 m/s²** |
| vTarget − vEgo, 50–80 km/h | med +1.5, p90 +5.2 | **med +5.1, p90 +11.8** |
| plus5 bursts in ~26 min | 7 | **0** |

The car ran a median 5 km/h under the plan and plus5 never fired once. It
bought a quieter bus — flips 9.6 → 6.0/min, TX 380 → 251 — **by not
accelerating**, which is the same trap that disqualified `vTarget − setpoint`
and the plan-slope gate earlier in this document.

So the accel side takes `v_target` raw, as it always did. What the symmetric
version was fixing — `sp_target` stepping several km/h when the braking latch
releases on a marginal positive, route 45b at 10:08:43 — is a **latch-flap**
problem. It belongs at the latch, or at a rate limit on the climb, not at the
destination. Unfixed for now; the lag it caused was worse than the flapping it
cured.

The plus5 landing guard is independent of all this and stays. *(plus5 itself
was removed 2026-11-10, see "±5 needs no threshold".)*

### The accel side inverts the plant

Since openpilot 0.11.2. The section above was measured on 0.11.1, whose `vTarget` was the MPC plan at
`action_t` and ran well ahead of the car (515: vTarget − vEgo p90 +4.0 km/h).
catpilot's 0.11.2 `vTarget` never implies more acceleration than `aTarget`
(it is capped at the speed `aTarget`'s own slope reaches), so it sits a median
~1 km/h ahead — **inside DCC's dead band**. The refit plant is
`a = 0.107 × (readback − vEgo − 1.17 km/h)`, fitted over 518 / 52c / 529 / 51b:
route 530 measured 0.03–0.04 m/s²
at a 0–2 km/h gap, 0.22 at 3–4, 0.33 at 4–6. POP's `aTarget` was unchanged
from 0.11.1 (530 p50/p90 0.16/0.36 vs 515 0.09/0.28); what changed is the
destination the setpoint chased, and the car crept.

So while accelerating the setpoint chases the gap that delivers `aTarget`, or
`vTarget` if that is further:

```
sp_target = max(v_target, vEgo + min(accel / K_DCC_UP + DCC_HOLD_OFFSET_KMH, ACCEL_BIAS_MAX))
```

`ACCEL_BIAS_MAX` = 12 km/h is the same bound as the decel side's. Small asks fade
the lift in (see "Small-ask lift fade" below).

The `max` keeps the 45c lesson — the destination is never capped at the ask —
and the lift applies only while `v_error > V_ERROR_DEADZONE`, the same gate
the plus branch has, so `vTarget` decides *whether* to accelerate and
`aTarget` *how hard*. (Lifting regardless would let the restore branch chase
the gap past that gate once `aTarget` ≥ ~0.25 asks for more than its deadzone.) `K_DCC_UP` is the
measured 0.107, not shaded like the decel side's `K_DCC`: there is no
overshoot-into-the-car to fear on the way up. There is no pending ledger on the
accel side, so steps in flight overshoot the gap by up to ~2 km/h at HOLD
cadence; vEgo closes that within a second.

Closed-loop bench (530/518/52c/529 × 3 seeds, the lever plant plus a planner
surrogate that reacts to the simulated speed: e2e feedback on the speed error,
`a_cruise` against speedlimitd's `vCruiseOut`; validated on 530 at delivered/
asked 0.40 sim vs 0.43 recorded):

| | current | inverted + below-latch |
|---|---|---|
| accel delivered / asked | 0.33 | **0.90** |
| accel at `aTarget` 0.1–0.4 | 0.07 | 0.20 m/s² |
| free-road time > 8 km/h under `vCruiseOut` | 240 s | 225 s |
| time > 2 km/h over `vCruiseOut` | 11.6 s | 21.1 s (mostly arriving faster at a limit drop) |
| braking delivered / asked, snap-ups | 0.76, 0 | 0.77, 0 |
| our plus frames / min | 107 | 175 |
| setpoint direction reversals / min | 3.5–3.9 | **6.0–11.2** |

Two limits to read it by. Under-speed time barely moves: POP itself asks only
0.1–0.15 m/s² there, and delivering that faithfully is still gentle — 0.11.1's
pull was the MPC `vTarget` asking for more than `aTarget`. And the reversals
scale with how strongly the surrogate planner answers the car's own speed
(6.0 with none, 11.2 at the strongest tried; 454's chatter was 19.3), which the
bench cannot know: **the on-car check is accel/brake pumping**, alongside
under-speed time and overspeed past `vCruiseOut`.

#### Small-ask lift fade

**Evidence (routes 53b/53e).** Every remaining setpoint flip contains an
accel-side up leg fired at `vT − vEgo ≈ 0.5 km/h`, the `V_ERROR_DEADZONE`:
`vTarget` leads the car by about 0.5 km/h in steady cruise. At `aT ≈ +0.1` the
lift put the setpoint at about `vEgo + 2.1 km/h`: about 1.6 km/h past
`vTarget` (0.4 km/h past its hold point `vT + DCC_HOLD_OFFSET_KMH`), enough that
the car overshot `vT` and the decel side took it back: a ±3 km/h cycle every
3–6 s.

**Formula** (`accel_lift_target`, `ACCEL_LIFT_FADE = 0.3`, the width of
`HOLD_OFFSET_FADE`):

```
lift_kmh  = accel / K_DCC_UP * min(1, accel / ACCEL_LIFT_FADE)
sp_target = max(v_target, vEgo + min(lift_kmh + DCC_HOLD_OFFSET_KMH, ACCEL_BIAS_MAX))
```

The lift term fades in linearly, so it is unchanged at `aT ≥ 0.3`; at `aT` 0.1
it is 0.31 km/h instead of 0.93. Continuous in `accel`.

**The floor keeps the 45c lesson.** The outer `max(v_target, ...)` stays: the
destination is never capped below `vTarget`, only the lift past it is faded.

**Bound.** The shortfall against the old law is `(a / K_DCC_UP)(1 − a / 0.3)`,
at most 0.70 km/h, at `aT` 0.15, and zero from 0.3 up.

**Dropped variant.** A hard cap at `vT` + hold offset + (aT − 0.1)/K_DCC_UP
(A0 = 0.1) was tried first and dropped: the informal replay sim gave only −1 to
−7 % flips. The same sim predicts the fade at flips −13 to −20 % and small-ask
delivery −6 to −13 % (unvalidated).

**On-car criteria.** Flips are judged per stratum, mix-standardised to the
53b/53e lead share (0.62). Baselines: lead-following 2.78/min, free road
1.08/min, standardised 2.13/min.

- Success: standardised ≤ 1.3/min (−40 %) and the driver no longer notices.
- Partial (the expected outcome): a 15–40 % flip cut.
- Under 15 %: revert.

Revert if any of these:

- small-ask delivery (aT 0.1–0.3, off flat) < 0.71;
- lead-following flips > 3.34/min;
- free-road lag behind vTarget (more than 2 km/h under vCruiseOut **and** more than 1 km/h behind vTarget) > 25 s per free-road minute (1.5× the 53b/53e pooled 16.9). Replaces the under-vCruiseOut line on 2026-11-18: on free road the e2e model sets the pace 99–100 % of the time (aT p50 +0.07..+0.13), so under-vCruiseOut time measures the model, not this controller. Route 545: 19.5;
- over-vT share > 1 %;
- hard/min > 2× baseline (0.27);
- any 0x194 reject while DCC is enabled;
- the driver reports sluggish acceleration;
- a flip cut under 15 %.

Rollback target: 3b21068.

**Result on 545 + 546 (f571a02).** Flips −19 % standardised (partial), flat
cruise −91 %, no logged revert line crossed. The driver reported sluggish
catch-up on 546, a revert line. The overall delivery figure (0.84) hid where
the loss sat: on asks at aT 0.03–0.10 the car got 0.28–0.30 of the ask against
0.77–0.82 before, and 0.70–0.74 against 0.87–0.93 at 0.10–0.20.

**Sustained asks get the full lift back** (`ACCEL_LIFT_FADE_HOLD = 2.0` s,
`ACCEL_LIFT_FADE_RAMP = 1.0` s, `accel_ask_age`). The flips and the
sluggishness separate by how long the positive ask has lasted, not by where the
car is against vCruiseOut (the fade's flip cut was lead-following more than
3 km/h under vCruiseOut, 2.62 → 1.51/min; near vCruiseOut it cut nothing):

| | 53b/53e | 545/546 (fade) |
|---|---|---|
| flips with the up leg within 2 s of the ask turning positive | 80 / 96 | 60 / 71 |
| small-ask time with the ask older than 3 s | 56–61 % | 56–63 % |
| delivery on those asks (aEgo 1 s later / aT) | 0.83–0.93 | 0.63–0.67 |

```
fade      = min(1, accel / ACCEL_LIFT_FADE)
sustained = clip((ask_age − ACCEL_LIFT_FADE_HOLD) / ACCEL_LIFT_FADE_RAMP, 0, 1)
lift_kmh  = accel / K_DCC_UP * (fade + (1 − fade) * sustained)
```

`ask_age` is the time since `actuators.accel` last turned positive; any
non-positive ask, a gas press or disengagement restarts it. Up to 2 s the law is
the fade; from 3 s it is the pre-fade law (3b21068); between, a linear ramp of at
most 0.7 km/h per second. The floor and the 0.70 km/h shortfall bound are
unchanged. Rough expectation from the logged split (not a validated sim): flips
about 1.55/min unstandardised against 2.20 before (fade 1.40), sustained-ask
delivery back near 0.83–0.93. On-car criteria and revert lines as above, with
the driver's catch-up feel the deciding check. Rollback target: f571a02.

### The command gate is a Schmitt trigger

A band wide enough to stop noise *starting* a braking episode is also wide
enough to abandon one halfway. Walking route 459's mid-episode releases — where
`|a_ego|` had reached 80% of demand and fell back under 50% while the demand
was still there — attributes them, and the split is stable across three drives:

**Route 45b measured it, and the targeted category is gone.** Attributing
releases from the TX stream instead of a re-derived model — was a minus1/minus5
actually going out within 200 ms of the release?

| attribution | 455 | 459 | **45b** |
|---|---|---|---|
| still commanding, DCC lagging | 93% | 77% | **95%** |
| error 1–3 km/h, **not** commanding | 0% | **19%** | **0%** |
| error under 1 km/h (nothing left to ask) | 4% | 3% | 5% |
| on the min-setpoint floor / bias cap | 3% | 1% | 0% |
| releases per engaged minute | 2.7 | 2.7 | **1.5** |

459's 13-of-70 deadzone abandonments become 0 of 40 on 45b (Fisher exact,
p = 0.004). What remains is DCC's own lag, which is the plant. Confirming the
band was live: commanding happens on **38.6%** of samples with the error
between 1 and 3 km/h on 45b, against 8.3% on 459 — n > 30k both.

Nothing else about 45b is interpretable. Its gain (66%), flips (9.6/min) and
TX rate (380/min) all sit inside the within-drive spread, and it carried a
second change — `MIN_SPEED_BUFFER` 5.0 → 1.0, taking the setpoint floor from 35
to 31 km/h. That floor change did take effect: time pinned to the floor fell
2.09% → 0.78% of engaged samples.

| cause (route 459, model-derived) | 455 | 459 | 45a |
|---|---|---|---|
| inside the 3 km/h deadzone | 51% | **51%** | 50% |
| still commanding, DCC lagging | 46% | 47% | 50% |
| bias cap (12 km/h) reached | — | 1% | — |
| setpoint on the 35 km/h floor | 3% | — | — |

The lag half is the plant and no constant fixes it. The deadzone half is ours:
as the setpoint closes on `sp_target` the error drops under 3, commanding
stops, vEgo keeps falling, the gap shrinks and the decel decays.

So the full deadzone **opens** an episode and `SETPOINT_HOLD_DEADZONE` = 1 km/h
**keeps it open**. Noise still cannot start an episode, which is the whole
anti-flip property; it just cannot close one early either. Restoring always
pays the full width — it is the release side, and being mid-episode is no
reason for the setpoint to be quicker to climb back. The narrow band belongs to
one episode: when the braking latch releases, `setpoint_commanding` clears and
the next episode pays the full entry price again.

Bench over 459 + 45a's real episodes:

| law | gain | flips/min |
|---|---|---|
| deadzone 3/3 | 44% | 3.0 |
| **enter 3 / hold 1** | **59%** | **3.3** |
| flat deadzone 1 | 68% | 7.0 |

Two-thirds of the decel a flat 1 km/h band would buy, for +0.3 flips/min
instead of +4.0. This is the asymmetry the deadzone note keeps the door open
for — but on the **enter-vs-continue** axis, not down-vs-up.

**`SETPOINT_BIAS_MAX` is not the lever here**, and was measured before this was
built: the cap accounts for 1 of 70 mid-episode releases on 459. It binds on
0.77% of engaged samples, and within that band the gap actually reaches 12 km/h
only 2.7% of the time (median achieved 8.4 against 12.0 asked). Raising it to
15 would be physically tidy — 15 × 0.0935 = −1.40, the plant's saturation
point — but it addresses ~1% of the symptom.

The debt-repay branch deliberately does **not** use this deadzone — it fires at
one step's yield. The deadzone exists to stop a noisy `a_cmd` churning
commands; repaying is a one-shot reconciliation with nothing noisy about it,
and leaving 3 km/h of the driver's set speed permanently borrowed is exactly
the failure the ledger exists to prevent.

Do **not** add lead compensation: `longitudinalActuatorDelay` is 0.7 for this
car, so the planner already computes vTarget/aTarget at that horizon.

#### The debt ledger

The restore branch only runs while openpilot is driving,
so every exit that stops us commanding parks the bias in DCC's setpoint memory:
the driver resumes expecting their set speed and gets one up to 12 km/h low,
braking into it. `setpoint_debt` is how many km/h the setpoint is still
below the point we borrowed it from, capped at `SETPOINT_BIAS_MAX`.

The hand-back point is `CS.out.vCruise`, **latched while openpilot is
driving**. It cannot be read live at repay time: `v_cruise` only tracks the
driver's stalk presses while openpilot is enabled
(`_update_v_cruise_non_pcm` returns early otherwise), so the value is
trustworthy only while we still have the car. It is range-checked 30–145 km/h,
the same way `register.py`'s cruise-ceiling memory does. The claim is dropped
entirely the moment the driver touches the stalk — their value stands, and
there is nothing live to reconcile against — and when `cruiseState.available`
goes away, since the setpoint memory goes with it.

Debt is **measured, not accounted**: `handback − cruiseState.speed`, capped.
An earlier version counted transmitted frames and was wrong — it pinned to the
cap after 4 frames (60 ms), because DCC only steps the setpoint once per 200 ms
slot, and the repay then declared itself settled after 0.6 s having actually
returned about 3 km/h. Reading the setpoint back is self-correcting: a step DCC
drops is still visible as debt and the repay simply continues. The tests model
DCC's one-step-per-slot behaviour for the same reason — a harness that holds
the setpoint fixed cannot see this class of bug at all.

The repay always lands **after a standby round-trip**, never during the
disengage itself: an openpilot disengage raises `cruise_cancel`, which outranks
the repay and takes DCC to standby first. The debt survives standby and is
settled when the driver brings DCC back — `CC.enabled` is still false at that
point, which is the state the repay branch is written for. It repays with
`plus1` at `SINGLE` for the same reason the restore branch does.

Repaying is not a new action, it is undoing one of ours, so it is not the kind
of button use the HMI rule (buttons are for deliberate actions only) forbids.
It is bounded by the ledger, gentle (≤ 0.19 m/s²), and yields immediately: the
enclosing guard drops it the moment the driver touches the stalk.

**Duty cycle is the risk to watch.** This raises decel commanding from 6.7% to
~47% of engaged time — 7× the 0x194 counter-overwrite exposure — while
direction flips stay flat (~4/min), so it is sustained commanding, not chatter
(an LPF on `accel` changes nothing). Every step is still +1 and every in-burst
slot is still overwritten, but sustained holds of this length are beyond
anything driven so far; the longest healthy hold on record is 6.28 s on route
44b. **Check the merged +1 rate on the first drive** — it should stay in the
94% band, not the 55% that flagged the slot law.

### How DCC accepts 0x194

**Read this before touching the counter.**

> **The rule.** DSC/DCC ignores the stock SZL frame when an emulated frame
> arrives a few milliseconds ahead of it. **Suppression is by TIMING, not by
> comparing counters.** The counter's only job is to increment by **exactly
> +1** on the stream that survives that timing filter.
>
> **Never emit a step other than +1 on 0x194.**

The stock SZL module emits its own 0x194 counter open-loop at 5 Hz (+1 per
200 ms slot). The controller injects a frame inside a `PRE_TICK_LEAD` (15 ms)
window at the end of each stock idle slot so ours lands first and stock's
arrives into the suppression shadow. `bmwcan.create_accel_command` builds the
frame with the special zero-initialised 0x194 checksum.

Because SZL's frames are only *sometimes* overwritten, our counter has to stay
+1 relative to whatever DCC last processed — which may be an SZL frame that got
through. That is what `cruise_burst_released` handles: after a pause long
enough for SZL to slip through, the next command resyncs from RX rather than
resuming our own sequence (see *The counter machinery* below).

**Correction, 2026-09-06.** This section previously stated that DCC accepts a
frame iff `(1 + M − K) mod 15 ∈ [1, 7]`, and that the counter-overwrite works by
keeping our counter inside a forward window. **That is not the mechanism**, and
building on it put DTC 5ECE + CD95 on the car twice (routes 44c seg 24, 450 seg
18): a change that advanced the counter 16 per slot instead of +1 per frame
dropped the merged stream's +1 rate from ~94% to ~55%, and DCC matured the fault
after ~95 s of engaged driving and latched cruise off. Reverted in `12a3f57`.

`cruise_burst_release_safe()` still carries the old `(1 + M − K) mod 15` test.
It is retained because it is what currently gates when the trailing `act=0`
overwrite stops, and that behaviour is field-proven — but its stated rationale
is wrong, and it should be revisited against the timing rule rather than
extended.

Evidence — merged 0x194 stream after timing suppression, fraction of +1 steps:

| route | build | +1 rate | outcome |
|-------|-------|---------|---------|
| 444 | pre resume-fix | 94.6% | no 5ECE |
| 44b | resume fix | 93.9% | no DTC, 11 segments |
| 44c | 16-per-slot counter | 55.9% | **5ECE + CD95** |
| 450 | 16-per-slot counter | 54.8% | **5ECE + CD95** |

#### The counter machinery

Everything below is field-proven and is the part of the file that still needs
on-car verification before any change (`cruise_cmd`, `cruise_burst_release_safe`,
the trailing block, the handoff latch, `PRE_TICK_LEAD`, `BURST_LIVE_WINDOW`).

- **Phase anchor.** `last_cruise_rx_timestamp` is refreshed when the RX counter
  advances *and* nothing was sent in the last two control cycles, so it locks to
  SZL's own 5 Hz idle clock rather than to our echo. The slot position is taken
  modulo 200 ms, which covers long bursts where the anchor is not refreshed.
- **Lead window.** `PRE_TICK_LEAD` = 15 ms before SZL's predicted tick — wide
  enough to catch at least one 10 ms control cycle with phase jitter. A frame is
  forced there whatever the cadence, so ours lands first and SZL's falls into
  the suppression shadow. Outside it, frames are throttled to the chosen
  cadence.
- **Counter.** A burst starts resynced to the RX counter; within it the counter
  steps +1 per transmitted frame on our own sequence. `M` counts overwritten
  slots (one per lead-window entry edge, tracked before any early return so
  throttled cycles still count) and `K` counts frames. SZL keeps emitting +1 per
  slot regardless, so our sequence drifts ahead of it by `frames_per_slot − 1`
  per slot — every in-burst slot must be overwritten; DCC cannot be relied on to
  catch up.
- **Trailing overwrite.** When commanding stops (or idles inside a deadzone)
  with the burst still live, neutral `act=0` frames continue at the burst's
  cadence until `cruise_burst_release_safe()` says SZL may take over. That gate
  still uses the retracted `(1 + M − K) mod 15 ∈ [1, 7]` test (see above), and
  it is what produced the protective `K ≥ 10` burst floor on the field-clean
  routes. A consequence: a short SINGLE burst can take longer than a 200–300 ms
  deadzone pause to become release-safe, so the pause is filled with trailing
  frames and the resume simply continues our +1 sequence.
- **Handoff latch.** Once we fall silent with release safe — or yield the bus
  to the driver — SZL's next tick is the frame DCC takes, and our private
  sequence is left behind it. Resuming on it breaks +1: route 444 measured 14 of
  these in 4 minutes (e.g. a 280 ms pause where SZL had reached 9 and we resumed
  at 3). `BURST_LIVE_WINDOW` (0.5 s) cannot catch it, because it outlives SZL's
  200 ms slot. So `cruise_burst_released` is a two-step latch: arm on the first
  silent cycle, fire once SZL's counter actually moves while we are still
  silent. Any transmission disarms it, so the gaps between our own 20–48 Hz
  frames never trip it — only a real silence spanning an SZL tick does. When it
  has fired, the next command starts a fresh burst resynced from RX.

## Steering command (`carcontroller.py` + `bmwcan.py`)

When `STEPPER_SERVO_CAN` is set and lateral is active, the torque fraction
from the lateral controller is scaled to Nm (`STEER_MAX = 12`), rate-limited
by `apply_dist_to_meas_limits` against the measured EPS torque
(`STEER_DELTA_UP/DOWN = 0.1 Nm/10 ms`), and sent as an Ocelot
`STEERING_COMMAND` in `TorqueControl` mode with an 8-bit checksum. On
disengage it issues `SoftOff` then `Off` frames. `bmwcan.SteeringModes` also
defines an `AngleControl` mode, but only torque control is used.

### Driver-spin hold

**Failure it removes** (2026-10-25)**.** The servo is a voltage-mode FOC actuator with a
no-load speed of ~210 deg/s at its output, ~143 deg/s at the column through
the 17:25 printed gears. When the driver spins the wheel *along* the command
faster than that, the voltage limit collapses the motor's output and
`STEERING_STATUS` reports 0–1 Nm while the controller keeps ramping. The panda
(`TorqueMotorLimited`, `max_torque_error` 1 Nm over a 6-sample window of the
reported torque) rejects the first frame more than 1 Nm above the report, and
a rejection resets its `desired_torque_last` to zero, so every following frame
above `max_rate_up` (0.25 Nm) is rejected too: the cascade ends only when the
command falls below 0.25 Nm. Five missing frames (50 ms) soft-off the servo
and `steerFaultTemporary` follows. Route 4f8 s0 t 47 s: unwinding a right
turn at 160 deg/s (column) while the law ramped 0.75 → 2.6 Nm, 17 rejected
frames, 120 ms soft-off. The hands-off variant of the same cascade (the
firmware speed cap holding the report 1 Nm under the command at working
torque, routes 4f4/4f7) was fixed in the servo firmware (gate at
`|cmd| <= 0.75 Nm`, 78ea367); this is the remaining class, and it cannot be
fixed in firmware because the limit is the motor's back-EMF.

**Mechanism** (`CarController._spin_hold`). After the normal
`apply_dist_to_meas_limits` rate limiter, while `steeringRateDeg` has the
command's sign and exceeds `SPIN_HOLD_ON_DPS` (150 deg/s column, released
below `SPIN_HOLD_OFF_DPS` 100, so a rate hovering at the threshold does not
toggle it), the command is capped at
`max(sign · steeringTorqueEps, 0)`: at or below what the servo itself reports,
and at zero when the report has the opposite sign.
The drop is instant (the panda allows any decrease); the rise afterwards runs
through the normal `STEER_DELTA_UP` limiter because `apply_torque_last` takes
the held value. The hold only lowers — a report above the command changes
nothing. Nothing is given up: at that speed the servo could not add torque.

**Decisions.** `steeringPressed` is *not* required: on this car it is the
voice button or the gas pedal (there is no column torque sensor), the 4f8
episode only had it set because the driver was accelerating, and a column
rate above the servo's no-load speed is by itself proof of an external hand.
Threshold 150 sits above the 143 deg/s the servo can reach on its own.
Replay over routes 4f1–4ff (2.8 h engaged, scratch `hold_replay.py`, panda
model calibrated to the logged src-193 rejections: 93/93 on 4f7 s0, 51/51 on
4f7 s13): 150/100 holds for 147 frames in total, turns the 4f8 burst's 27
model violations into 0; 180/120 fires 23 frames and misses it; 120/80 fires
405 frames for nothing more.

**Verify on the car.** `carOutput.actuatorsOutput.torqueOutputCan` below
`carControl.actuators.torque × 12` while `|steeringRateDeg| > 150` marks a
hold; the test is zero `steerFaultTemporary` and zero src-193 bursts outside
startup/stop on drives with fast hand steering.

### Servo re-arm after soft-off

**The latch** (2026-10-26)**.** When the servo misses the command stream for 5 frames
(`CAN_rx_validate_tick`, firmware `main.c`) it enters `SOFT_TORQUE_OFF`: it
ramps its output to zero at 2 Nm/s, sets `CONTROL_STATUS` bit2, and from then
on ignores every `TorqueControl` frame. Only an `Off` frame clears the latch
(`StepperCtrl_setMotionMode` resets `enableSoftOff` in `STEPCTRL_OFF` alone;
`Msg.h`: "Command Off after SoftOff to re-enable control"). The controller used
to keep sending `TorqueControl` into the dead servo. Its only exit was the
carstate debounce: 10 frames of the bit raise `steerFaultTemporary`, selfdrived
drops `latActive`, the `SoftOff` branch sends frames carrying the *reported*
torque and waits for it to reach exactly zero before the `Off` goes out, and
the reported torque is the servo's own 2 Nm/s decay. Logged dead steering:
990 ms on route 4f7 s0 (93 rejected frames, 12 `SoftOff` frames), 110 ms per
event on 4f7 s13 (three events). The logged `Off` → bit-clear lag is under one
10 ms frame in every case.

**Mechanism** (`CarController._servo_rearm`, `CarState.servo_soft_off`).
Carstate exposes the raw bit (no debounce). While lateral is active and the bit
is set, the controller sends one `Off` frame instead of the torque frame, sets
`apply_torque_last` to zero and clears the spin hold; the next frame resumes
`TorqueControl` ramping from zero through the normal `STEER_DELTA_UP` limiter.
Zero is not a choice: the panda's rate base is zero after the violation that
starved the servo, so a resumed command above 0.25 Nm would be rejected and
the servo starved again. For `REARM_HOLDOFF_FRAMES` (5) after the `Off` the
bit is not re-read while the status catches up; still set afterwards, another
`Off` goes out. The holdoff stays below the 10-frame debounce, so a latch an
`Off` cannot clear still surfaces as `steerFaultTemporary` exactly as before.
The `SoftOff`/`Off` branches reset the holdoff and never re-arm: a soft-off
we commanded is cleared by our own `Off`.

**What it buys.** The recovery drops from the fault debounce plus the servo's
decay (110–990 ms) to about two frames plus the ramp, with no
`steerFaultTemporary` and no alert. It also covers a quick disengage/re-engage
that lands on a servo still latched by our own `SoftOff` (previously dead
until the next fault). The panda always passes mode 0 (`safety/bmw.h`), and
mode 0 carries zero torque, so the re-arm frame can never be rejected.

**Verify on the car.** A re-arm is one `carOutput.actuatorsOutput.torqueOutputCan`
frame at exactly 0 while `carControl.latActive` is true, followed by a ramp
from 0.1 Nm; `can` src 1 0x22E with mode 0 while engaged. Expect
`steerFaultTemporary` to stay zero even on a drive that produces a src-193
burst, and the servo soft-off bit (`CONTROL_STATUS` bit2; the field is the
upper nibble of 0x22F byte 1, so frame byte 1 bit 6) to last at most 3 status
frames.

### Servo torque ceiling

Added 2026-11-02. The panda's `TorqueMotorLimited` check (`dist_to_meas_check`) allows a servo
command of at most `max(reported over the last 6 STEERING_STATUS samples, 0) +
max_torque_error` (1 Nm) — and the mirror image for negative commands. The
carcontroller's `apply_dist_to_meas_limits` never mirrored it
(`STEER_ERROR_MAX = 999` since the port), so wherever the servo could not follow
the command the panda was the first to notice.

Route 511 seg 1 (~22 km/h, tight turn, wheel −100..−143°): the controller ramped
to 9.6 Nm while the servo reported 6.4–8.8 Nm, saturated at 8.4–8.8 (no report on 4f7–511 exceeds
8.8 Nm). Seven frames were rejected, the servo soft-offed, the re-arm sent an
Off and re-ramped from 0, and the wheel sprang back ~16° in 0.25 s; it repeated
1 s later. Lateral stayed active, but each cycle is a visible kick.

`CarController._servo_ceiling` runs after the spin hold on every TorqueControl
frame: the command is lowered (never raised) to `max(max(servo_reports), 0) +
SERVO_CEILING_MARGIN_NM` (negative: the mirror). `servo_reports` holds the last
`SERVO_CEILING_SAMPLES` = 5 reports, appended every frame in every mode — one
fewer than the panda's window, so it lies inside whichever window the panda
holds; the margin 0.875 Nm is one wire quantum under the panda's 1 Nm.
`apply_torque_last` takes the capped value, so the rate base is what was sent.
A servo that tracks the command never meets the ceiling: a replay over routes
4f7–511 (113 min engaged) binds only at the two 511 bursts and at the 4f7
soft-offs from before the spin hold. The spin hold stays: while the driver
spins the wheel along the command it holds at the report itself (margin 0).

## Panda safety

`safety/bmw.h`: compiled C, safety model id **37** (`bmw`), declared in `plugin.json`'s
`cereal.safety_models`. Enforced independently on the Panda:

- **safetyParam `BMW_PARAM_STEPPER_SERVO` (bit 0)**: set by `interface.py` when
  the fingerprint sees the servo (0x22F on F-CAN or AUX-CAN). With it, the servo
  status is RX-checked and steering commands are allowed. Without it, neither:
  a car with no servo engages longitudinal-only instead of the panda holding
  `controls_allowed` false on a missing 0x22F, which selfdrived reports as
  `controlsMismatch` (route 4a7, servo unplugged). Firmware before this change
  ignores the param, so update the plugin first and flash second.
- **TX allow-list**: `CruiseControlStalk` (0x194, PT-CAN and F-CAN), UDS to the
  DME on PT-CAN (0x7E0 / 0x7DF), and — servo param only —
  `STEPPER_STEERING_COMMAND` (F-CAN / AUX-CAN).
- **Torque limits**: `TorqueMotorLimited`, max **12 Nm at every speed**; rate up
  ≤ 0.25 Nm/10 ms (2 units of 0.125 Nm), rate down ≤ 1.0 Nm/10 ms (tightening to
  the controller's `STEER_DELTA_DOWN` = 0.1 needs on-car validation of the
  disengage/SoftOff decay path first); RT delta 25 Nm/250 ms.
- **The speed scaling is configured but inert.** `max_torque_lookup` asks for 8 Nm
  at 80 km/h and 4 Nm at 100 km/h, but opendbc's lookup reads `vehicle_speed`,
  which `bmw.h` never updates (it fills only its own `bmw_speed`), so the lookup
  always returns the 12 Nm of standstill. The safety suite expects 12 Nm at every
  speed and does not catch it. Fixing it is a firmware change that would start
  rejecting commands at speed, so it needs on-car validation (see *Known issues*).
- **Firmware build/flash** (2026-08-14): `safety/build_firmware.sh` injects the
  plugin-owned `bmw.h` + `tests/test_bmw.py` into the firmware workspace
  (`~/openpilot`, dzid26 fork with the F4-capable `OxygenLiu/panda`; panda
  pinned at `a0848226`), runs the safety suite, builds
  `panda-bmw-fw/board/obj/panda.bin.signed`, and restores the workspace tree —
  no opendbc fork is maintained. Flash from the C3 with the stack stopped;
  note the device lib's `Panda.flash()` hangs on F4 re-enumeration and
  hardcodes H7 sector layout — call `Panda.flash_static(handle, code,
  mcu_type=McuType.F4)` with the panda already in bootstub instead.
- **Safety-model ordinal on openpilot 0.11.2 and later, 1.0 included** (2026-11-02): upstream
  opendbc declares `SafetyModel.bmw @37` (with byd @35, volvo @36, mg @38),
  so the manifest's injection is a no-op and openpilot asks the panda for mode
  37; the 0.11.1 base asks for the firmware workspace's `SAFETY_BMW` 35. The
  build registers `bmw_hooks` under both, so one image serves both bases and
  can be flashed and verified on 0.11.1 before the base moves. The script
  refuses if 37 is already taken in the workspace; the safety suite runs again
  through 37 (servo and no-servo configs) and checks 36/38 stay unknown. A
  panda still on the 35-only image (`a552508f`, Sep 30) will not enter BMW
  safety under 0.11.2 or 1.0 and nothing engages: flash the dual image first
  (signature `39f4d7f6`, `DEV-a0848226`, 58660 B).
- **RX checks** on brake, gas, speed, either cruise-status message and the
  stalk, plus the stepper status when the servo param is set.
- `disable_forwarding = true`; cruise-engaged state is taken from the DCC/NCC
  status messages.
- **LKA mode** (2026-08-14): DCC engaging latches `controls_allowed`; DCC
  dropping does NOT clear it (lateral continues while the driver owns
  gas/brake), and `brake_pressed` is deliberately not reported — brake means
  "drop to LKA", not "kill steering". Openpilot owns ALL disengagement
  semantics (two-stage cancel etc.); panda follows it down via the stock
  firmware heartbeat (`controls_allowed && !heartbeat_engaged` for 3 s clears
  `controls_allowed`; lost heartbeat → SILENT) and enforces the torque limits.
- **No servo, no LKA** (route 4ac, 2026-10-01): without `STEPPER_SERVO_CAN`
  the mode is bypassed in openpilot alone — `lka_mode` adds `pcmDisable` on any
  DCC drop and leaves brake/cancel to stock, `should_button_enable` drops the
  sub-30 stalk engage, and the UI shows no LKA badge or grey border. The
  firmware needs no change: the stalk latch still sets `controls_allowed`, but
  with openpilot disengaged the heartbeat clears it within 3 s, the servo param
  blocks 0x22E, and carcontroller sends no 0x194 while DCC is off.

## LKA mode

`lka_mode.py`, hook `selfdrived.events_filter`. DCC's 30 km/h minimum makes
intersection turns fully manual in stock form. The filter keeps lateral engaged
when DCC drops (cancel press, brake press, or DCC's own min-speed cutout), so the
driver owns gas and brake while the servo keeps steering:

```
FULL (lat+long, DCC on) --cancel/brake/DCC drop--> LKA (lat only) --cancel--> OFF
```

The panda side is in *Panda safety* (LKA mode, No servo).

- **Stage 2 keys on the cancel press's rising edge.** `buttonCancel` fires on both
  the press and the release edge, and the stage-1 release lands after DCC has
  already dropped, so acting on the release would cascade straight to OFF.
- **openpilot must not claim longitudinal authority in LKA.** The path is
  physically inert there (carcontroller sends stalk commands only while
  `cruiseState.enabled`), but checks that key off `carControl` would still
  believe it is driving. The filter strips `pedalPressed`, which was the only
  event that dropped `CC.longActive` on this car, so it adds
  `gasPressedOverride`: `ET.OVERRIDE_LONGITUDINAL` clears `CC.longActive`. Without
  it, on route 411 seg 5 (09:59:33) a 0.85 g driver brake in LKA ran
  `ExcessiveActuationCheck`'s longitudinal branch against the driver's own
  deceleration and latched an "Excessive Actuation" soft-disable that blocked
  re-engagement for the rest of the drive. `State.overriding` keeps `latActive`
  (it is in `ACTIVE_STATES`) and still yields to `USER_DISABLE`, so the stage-2
  cancel is unaffected.
- **Sub-30 stalk engage on a fresh boot** (route 418 seg 0, 2026-08-22). `card.py`
  calls `initialize_v_cruise` only on the `carControl.enabled` rising edge, so
  `carState.vCruise` is 255 (unset) until openpilot has engaged once in the
  drive. Stock refuses entry on any `accelCruise`/`resumeCruise` event while
  `vCruise` > 250 (`resumeBlocked`), a guard against resuming a cruise that was
  never set. Below `minEnableSpeed` this port's own engage gesture *is* an
  `accelCruise` release (`carstate.should_button_enable`), so request and block
  land on the same frame and LKA could never be entered. The filter clears
  `resumeBlocked` on exactly those frames: DCC off, below `minEnableSpeed`,
  `accelCruise`/`decelCruise` release. Nothing the guard protects is at risk:
  card initializes `v_cruise` on the enable edge either way, and LKA holds no
  longitudinal authority. A resume press, any press at DCC speeds and every other
  `NO_ENTRY` alert keep stock behaviour.
- **`startupCruiseCanceled`** (openpilot 1.0: "Cruise Canceled: Cruise was on at
  startup", permanent, with the disengage chime) fires when
  `cruiseState.enabled` is already true on selfdrived's first valid frame. Here
  that is DCC's `CruiseActive` and openpilot never cancels DCC for it, so the
  alert is false. It can happen when selfdrived restarts mid-drive with DCC
  engaged, so it is stripped in every state.
- **Gears** (route 3fb seg 2, user ruling 2026-08-16). Any definite gear other than
  Drive disengages at once, FULL or LKA, through `pcmDisable` (`USER_DISABLE` with
  the normal chime; it never occurs otherwise on this car with a servo, since
  `pcmCruise` is false) instead of `wrongGear`'s "Gear not D" countdown.
  `unknown`, a transient CAN glitch, stays with the stock soft-disable so one bad
  frame cannot disengage. Entry gating is stock's `wrongGear` `NO_ENTRY`.
- **Everything else passes through** and still fully disengages: driver
  monitoring escalation, doors, seatbelt, steering faults, soft disables.
  Stripping `pedalPressed` while engaged also neutralizes
  `DisengageOnAccelerator` on this car.
- **No servo, no LKA.** openpilot then follows DCC: any DCC drop disengages, brake
  and cancel are stock, and the sub-30 stalk engage is off. Route 4ac (servo
  unplugged) had sat in LKA for 14 s with nothing steering. Unreadable `CarParams`
  count as no servo: that fails toward stock disengagement, never toward a
  phantom LKA.
- **Duplicated constants.** `MIN_ENABLE_SPEED` and `STEPPER_SERVO_CAN` are copies
  of the values in `bmw/values.py`, because this module runs inside selfdrived,
  whose import graph must stay clear of the car interface. The filter is built on
  the first hook call: the hook passes no `CarParams`, and selfdrived blocks on
  the `CarParams` param before its first update.

## Auto Lane Change (`auto_lane_change.py`)

Hook `desire.lane_change_confirm`, called by catpilot's `DesireHelper` in modeld on every model
frame. Off by default (Driving panel toggle, file `data/AutoLaneChange` = `1`, read once a second).
A `True` replaces the steering-wheel button; it is not a faked press, because `steeringPressed`
also feeds driver monitoring, the learners and the lateral controller.

**Nothing checks the next lane**: the E90 has no blind-spot sensor. A wrong or early start is the
failure that matters, so every doubtful case leaves the start to the button.

- **When.** On the CAN bus (0x1F6) there is one frame per flash, 0.64 s apart. The first still carries
  the idle bit, so `carState` shows the blinker 0.64-0.66 s after it. `AUTO_AFTER_S` = 1.28 s later is
  the end of the third flash, 1.92 s after the first frame. Traffic law asks for at least three
  flashes before the lane change: never lower it. At 20 Hz it falls on the 26th frame after the first
  one with the blinker (1.30 s). Time is counted in calls, so dropped frames only make it later.
- **Conditions.** The signal began from both blinkers off while steering control was active and the
  toggle on; since then the same single blinker, steering control and toggle without a gap and no
  brake; `vEgo` >= 50 km/h on the trigger frame. The first miss ends it until the next signal, also when
  the signal is held. Once per signal.
- **Other side.** Not within 3 s of the other blinker having been on, with or without a gap: pushing
  the stalk too far when cancelling must not send the car the other way. This looks at the other
  blinker itself, so hazard lights block both sides for 3 s, and in left, right, left within 3 s only
  the button starts the last one. Tracked with the toggle off too.
- **One blinker left over from the hazard lights** is not a new signal: no idle frame announces it, so
  its flashes cannot be counted.
- **Flashes per flick.** The car must be coded to more than three flashes per flick (the
  reference car: five), or the blinker ends about when the trigger comes.
- **Replay** on routes 5cb-5f0 (205 signals, buttons removed): the 150 signals that meet the rules each
  started once, 1.30-1.35 s after the blinker in `carState` and at least 1.98 s after the first CAN frame;
  the other 55 did not start. Toggle off: identical to upstream on every frame.
- The module runs in modeld: standard library only, nothing from the UI.

## Fault code scan (`dtc_scan.py`, `kwp.py`, `dtc_ui.py`)

At each ignition-on the plugin reads the BMW fault memories of the modules it can reach, shows a coloured
service icon on the driving screen (only when there is something to act on) and, on the user's confirmation, clears the codes at the next
ignition-on. Off by default (Driving panel toggle **Fault Code Scan**, file `data/DtcScan` = `1`).
Only for `BMW_E90` and `BMW_E82`; any other car returns immediately.

### The window

The panda's BMW safety allows only `0x194`, `0x7E0`/`0x7DF` and the servo, so `0x6F1` diagnostics cannot
go out while driving, and nothing in `safety/bmw.h` changed for this. At ignition-on pandad holds the
panda in **ELM327 safety** (param 1: 11-bit `0x600`-`0x6FF`, 8-byte frames) until `ControlsReady` and
`CarParams` are set, which happens after `FirmwareQueryDone`. catpilot's `card.py` runs the side-effect
hook `car.post_fingerprint` right after fingerprinting and before `FirmwareQueryDone`, handing the
plugin card's `can_recv`/`can_send`. `dtc_scan.on_post_fingerprint` does all of its transmitting
inside that hook and nowhere else. The hook is not called when `CI` is injected (replay).

Order: brand check, toggle (off: no transmit, no `dtc.json`, and a queued clear request is deleted),
300 ms listen, queued clear, scan, atomic write of `data/dtc.json`, one `bmw_dtc_scan` cloudlog event
(with `duration_s`). Capped at **3.0 s** from entry; the hook never raises.

### Frames

E9x modules speak KWP2000 over ISO-TP with extended addressing.

| | id | data |
|---|---|---|
| request | `0x6F1`, bus 0 | `[addr len SID ...]`, 8 bytes |
| read faults | `0x6F1` | `[addr 04 18 02 FF FF 00 00]` |
| clear | `0x6F1` | `[addr 03 14 FF FF 00 00 00]` |
| flow control | `0x6F1` | `[addr 30 00 02 00 00 00 00]` |
| reply | `0x600 + addr` | `[F1 PCI payload ...]`; `58 N (hi lo status) x N` for a read, `54 FF FF` for a clear |

**Every frame is padded with `0x00`, not `0xFF`.** EGS ignores FF-padded frames; DME, EKP and DSC accept
00 (INPA's broadcast capture shows the same). ELM327 only passes 8-byte frames, so INPA's 6-byte
frames cannot be copied byte for byte. `kwp.py` holds the pure framing and parsing (`request_frame`,
`flow_control_frame`, `Reassembler`, `parse_read_dtc`, `parse_negative`, `parse_clear`), stdlib only.

Replies and `0x1A0` (vehicle speed) are accepted from **src 0 only**: during ELM327 bus 2 mirrors the
PT-CAN (every frame also arrives as src 2), the hook's own TX echoes as src 128, and a panda-rejected
TX comes back as src 192 (counted as `tx_rejected`; a rejected first request stops the scan).

### The four modules

| addr | module |
|---|---|
| `0x12` | DME (engine) |
| `0x17` | EKP (fuel pump) |
| `0x18` | EGS (transmission) |
| `0x29` | DSC (stability) |

`MODULES` is exactly these four: they are the only ones reachable from the C3. The user's INPA
identification lists 18 modules (JBBF, MRS, CDC, CAS, DWA, SINE, FZD, KOMBI, MOSTGW, CCC, PDC, FAS, FRM,
IHKA besides these four), but those sit on K-CAN / MOST behind the gateway and answer a tester on
the OBD port only; their replies never reach the PT-CAN the C3 listens on. Their codes are out of
reach, and the page says nothing about them. The F-CAN and a functional-broadcast probe that checked
this were one-shot runs and have been removed.

EGS answers a read with `7F 18 78` (response pending) and then `58 ..` about 20 ms later; the scan treats
`78` as "keep waiting" for reads and clears alike.

### Guards

- Foreign `0x6F1` on src 0 in the 300 ms listen (INPA attached): `skipped: "tester_present"`, no frame
  sent, a queued clear is kept. The same frame appearing **mid-scan** (INPA plugged in after the listen)
  stops the hook before the next frame, with the same skip reason; what was read so far stays in
  `dtc.json` (codes already found still show red).
- Standstill = `0x1A0` <= 0.5 km/h, tracked on every drained batch; before **every** request,
  flow-control or clear frame the latest speed must be <= 0.5 km/h and <= 0.5 s old, else the hook
  stops at once (`skipped: "moved"`, unasked modules `not_asked`, clear kept). Other skips: `"moving"`,
  `"no_speed"`.
- Per module 150 ms for a read, 1.0 s for a clear; the whole hook stops at 3.0 s.

### Clear

Only on the user's confirmation, only to modules that reported codes, only at standstill.
`data/dtc_clear_request.json` = `{"modules": [{"addr": 41, "codes": ["5E20"]}]}` (the codes shown when the
user confirmed), validated on read (unknown address, bad codes, duplicates: file deleted, nothing sent). An empty `modules` list is deleted too, so the icon cannot stay yellow with nothing queued.
At the next ignition-on, per module: read `18` first and record the codes; only a valid positive read
whose codes are all in the confirmed list permits `14 FF FF` (a code the user has not seen gives
`cancelled:new_codes`, no clear, and the module shows red with the new list). `54` = ok, after which the
module is read again and that read becomes its `modules[]` entry; `7F 14 xx` = `refused:0xNN` and
`no_reply` keep the module queued (`7F 14 78` extends the 1.0 s wait). There is no Cancel for a queued
clear: a code that returns at the next ignition-on is a persistent fault that needs real service.
The DME may refuse with the engine running; the page then says to cycle the ignition (START without
the brake).

### Files (`data/`, runtime `/data/plugins-runtime/bmw_e9x_e8x/data/`)

| file | written by | content |
|---|---|---|
| `DtcScan` | Driving-panel toggle | `1` = on; absent / anything else = off |
| `dtc.json` | `dtc_scan.py` | schema v1: `boot_id`, `scan_mono`, `skipped`, `tx_rejected`, `modules[{addr, name, reply, codes[{code, status}]}]`, `clear[{addr, name, before, result}]` |
| `dtc_clear_request.json` | `dtc_ui.py` on Clear | the queued clear; deleted by the scan when done, and by the toggle when switched off |

### UI (`dtc_ui.py`, drawn from `ui.render_overlay`)

A round icon as tall as the temperature block's background (160 px with the usual 64 px font) sits 20 px
left of the block, bottom-aligned with it; with the block hidden it is a fixed 144 px at the block's place. The
tap zone is the icon's square, and the glyph scales with it. `ui_overlay.py` calls `dtc_ui.draw` on every path once the font is loaded, so
the icon shows with the engine data overlay off or no temperature data. `dtc.json` counts as this
start's scan when its `boot_id` matches and `started_mono <= scan_mono <= now` (`started_mono` =
`deviceState.startedMonoTime`); anything else, or a missing, truncated or wrong-schema file, shows
nothing.

| icon | meaning |
|---|---|
| none | no codes found, or nothing usable: not run, tester attached, car moving, no speed, scan interrupted (drove off or 3.0 s cap), no module answered (incl. panda rejected the frames). No icon, no tap zone, no page |
| red | at least one code (also in an interrupted scan) |
| yellow | a clear is queued (overrides red) |

`load_state` returns `colour` `'red' | 'yellow' | None` plus a `reason` for the None cases ("no fault
codes", "scan interrupted", "no module answered, panda rejected N frames", ...). The reason is kept
for diagnostics and tests only; nothing displays it, and `dtc.json` (skip reason, `tx_rejected`,
per-module replies) remains the place to look for why a scan showed nothing.

Tapping the icon opens the **Vehicle service** page only when the car is stopped (`carState.standstill`).
It lists the scan age ("N min ago"), one row per code (`DSC (0x29)   5E20   status 0x24`), a "No reply:" line,
the clear results of the last start and, when a clear is queued, "Clear pending - cycle the ignition".
Buttons: **Ignore** (back; nothing is remembered) and **Clear** (only when red and at standstill; a
ConfirmDialog "Clear fault codes in N module(s) at the next ignition-on? Clearing also resets emission
readiness and may reset learned adaptations." and then the request file; the icon turns yellow).
The page shows about seven text lines. If the code rows do not all fit, the last line reads
"... N more (not cleared)" and the request holds only the modules whose codes were **all** displayed
(`plan_page`): Clear never queues a code the user did not see, N in the confirm text counts exactly
those modules, and with no fully shown module the Clear button is hidden. The page is reachable only while the icon is red or yellow. A pushed page hides
the road view and the alerts, so it closes itself when `vEgo` > 0.5 m/s, after 10 s while started, when
`started` turns False, or when the state turns None (the scan file changed under it), popping a stacked
ConfirmDialog with it (`ui.pre_end_drawing`, like `c3_compat/ssd_overlay.py`). The tap is registered as an
overlay zone so it does not toggle the sidebar. All UI imports are lazy.

### Limits

- Only the four PT-CAN modules; body, MOST and gateway codes need INPA.
- Code numbers and the raw status byte only: BMW's text tables are proprietary.
- Start-up cost: 300 ms listen plus 150 ms per silent module, so about 0.9 s worst case for a plain
  scan; a clear adds up to 1.0 s per module; hard cap 3.0 s.
- A clear can also reset readiness / adaptation flags on some ECUs, as INPA's clear does.
- Not run while the car moves or while a tester is attached; no polling while driving.

### Verified on the car (routes 5be-5c8, 2026-12-19)

- 5be-5c1: INPA's `[addr 04 18 02 FF FF]` is answered by DSC and DME on the PT-CAN (bus 0), empty memory =
  `f1 02 58 00`.
- 5c2-5c8: with the C3 as tester only DME, EKP, EGS and DSC answered; EGS answers only 00-padded
  frames and replies `7F 18 78` then `58` within ~20 ms; the body modules stayed silent. The clear
  `14 FF FF` was answered `54 FF FF` by each module (DSC about 100 ms after the request).
- Not yet verified on the car: a clear over a real stored code, and the UI page.

## Hooks

From `plugin.json` — **eleven** hooks:

| Hook | Function (module) | Purpose |
|---|---|---|
| `controls.lat_controller_init` | `on_lat_controller_init` (`bmw.latcontroller`) | installs the custom BMW lateral controller — see [LATERAL_CONTROLLER.md](LATERAL_CONTROLLER.md) |
| `controls.post_actuators` | `on_post_actuators` (`register`) | overwrites `actuators.speed` with `long_plan.vTarget` (time-aligned with aTarget) for the DCC v_error gate |
| `car.cruise_initialized` | `on_cruise_initialized` (`register`) | cruise-ceiling memory: restore `v_cruise_kph_last` (30–145 km/h) on re-engage; otherwise (unless stock resumed the last speed) start at `INITIAL_ENGAGE_KPH` = 100 km/h or the current set speed if higher — openpilot 0.11.2 dropped its 105 km/h experimental-mode start (#39077). In speedlimitd's default mode its `car.v_cruise_update` hook writes MAX into the set speed from the next tick on, so this result only lasts without speedlimitd, without a limit from it, or in its manual mode |
| `car.post_fingerprint` | `on_post_fingerprint` (`dtc_scan`) | fault-code scan and queued clear inside the ignition-on ELM327 window (see Fault code scan) |
| `desire.lane_change_confirm` | `on_lane_change_confirm` (`auto_lane_change`) | start the lane change at the end of the third flash when the toggle is on (see Auto Lane Change) |
| `ui.vehicle_settings` | `on_vehicle_settings` (`register`) | append the Auto Lane Change, Engine Data Overlay, Fault Code Scan, K-CAN on CAN2 (only when catpilot has the param) and Lateral Damping rows + the Resume Button note to the Driving panel's vehicle section (only when `CP.brand == 'bmw'`) |
| `ui.render_overlay` | `on_render_overlay` (`ui_overlay`) | draw coolant temperature and fuel consumption on the driving HUD, then the fault-code service icon (`dtc_ui.draw`) |
| `ui.pre_end_drawing` | `on_pre_end_drawing` (`dtc_ui`) | auto-close the fault page (and a stacked confirm dialog) on drive-off / 10 s / `started` False |
| `device.health_check` | `on_health_check` (`register`) | report whether the BMW interface registered into opendbc |
| `selfdrived.events_filter` | `on_events_filter` (`lka_mode`) | LKA two-stage disengagement: strip brake/first-cancel disengage events so lateral survives DCC dropping; a cancel press that starts in LKA fully disengages; any definite gear other than Drive disengages directly (stock soft-disable only for `unknown` glitches). Without a servo: no LKA — a DCC drop disengages, brake/cancel are stock |
| `ui.state_tick` | `on_ui_state_tick` (`ui_overlay`) | LKA border shows the override grey (UIStatus.OVERRIDE, same as gasPressed while engaged); never without a servo |

The `ui.vehicle_settings` hook is **dispatched by** the `ui_mod` plugin from
inside its Driving panel: when a car is detected, ui_mod draws a vehicle
heading (brand emblem from `logos/icons/bmw.png` via `CP.brand`, plus the
fingerprint) and runs `ui.vehicle_settings` to collect car-specific rows —
this plugin's `on_vehicle_settings` is the producer. These rows render within
the Driving panel.

## Configuration / params

Params are **files in the plugin's `data/` dir** (runtime:
`/data/plugins-runtime/bmw_e9x_e8x/data/`), read/written via `register.py`'s
`_read_param`/`_write_param`. Never `/data/params/d/` (`CanSpeedBus2Kbps` below is
a catpilot param). `plugin.json` declares only `AutoLaneChange`,
`CruiseCeilingMemory` and `TemperatureOverlay`.

| param | default | live? | note |
|---|---|---|---|
| `TemperatureOverlay` | on | yes (read each frame) | coolant temp + fuel consumption on the HUD; Driving-panel toggle "Engine Data Overlay" |
| `AutoLaneChange` | off | yes (read once a second in modeld) | `1` = the lane change starts by itself after three blinks; Driving-panel toggle |
| `DtcScan` | off | at the next ignition-on | fault-code scan; Driving-panel toggle (off also deletes a queued clear) |
| `LateralDamping` | `0` (Off) | latched at each engagement | selector level `0`..`3` = Off / Low / Medium / High, anything else = Off; Driving-panel selector. Rate feedback on the wheel motion, scaled by a curvature gate: none below 0.0005 1/m, full from 0.001 1/m (low-passed desired curvature). See LATERAL_CONTROLLER.md, *Current law* |
| `LateralDampingGate` | on | latched at each engagement | no UI; `0` = damping without the curvature gate |
| `CanSpeedBus2Kbps` | absent | after a reboot | **catpilot param** (not a plugin file): panda bus 2 speed in kbit/s for K-CAN, see *K-CAN on CAN2*; Driving-panel toggle "K-CAN on CAN2" writes `100` / deletes the key |
| `CruiseCeilingMemory` | on | yes (read on engage) | restore last set-speed ceiling on re-engage within a drive; no UI, `0` in the file turns it off |
| `SteerAngleOffset` | 0.0 | yes (1 Hz) | persisted steering-angle zero offset; updated from the `steer_angle_offset` plugin-bus topic, **not** a user-facing toggle |

`torque_params.toml` (LAT_ACCEL_FACTOR / MAX_LAT_ACCEL_MEASURED / FRICTION per
platform) is folded into opendbc's torque params at load time. Lateral-timing
knobs (chiefly `steerActuatorDelay = 0.4`) live in `interface.py`; see
[LATERAL_CONTROLLER.md](LATERAL_CONTROLLER.md).


## Telemetry

Plugin-bus topics. The `bus_logger` plugin records every topic into the rlog as
`pluginBusLog` entries (its cereal schema is injected by `install.sh`):

| topic | rate | source | payload |
|---|---|---|---|
| `bmw_lat_control` | 20 Hz | `bmw/latcontroller.py` | full lateral-controller state — see LATERAL_CONTROLLER.md §9 |
| `bmw_temps` | 0.2 Hz | `carstate.py` | `coolant`, `oil`, and `servo` (servo board) when a servo is fitted (°C); HUD shows coolant, COD shows coolant and oil |
| `bmw_fuel` | 2 Hz | `carstate.py` | `lph` (L/h), `l100` (L/100km or null < 5 km/h), `drive_l` (L since card start) |
| `speedlimit_cmd_car` | on press | `carstate.py` | `{'action': 'toggle_confirm'}`: speedlimitd switches between its default and manual mode |
| `steer_angle_offset` | in (1 Hz) | consumed by `carstate.py` | live steering-angle offset from any publisher (none exists today) |

## Key files

```
bmw_e9x_e8x/
  plugin.json           # manifest: 11 hooks, 3 declared params, safety model bmw=37
  register.py           # monkey-patch registration + 4 hook callbacks + param IO
  ui_overlay.py         # engine data overlay + LKA badge (ui.render_overlay), LKA border (ui.state_tick)
  fuel_drive.py         # last-drive fuel record for the Home screen (called from ui_overlay)
  auto_lane_change.py   # lane change after three blinks (desire.lane_change_confirm, in modeld)
  lka_mode.py           # LKA two-stage disengagement (selfdrived.events_filter)
  dtc_scan.py, kwp.py   # fault-code scan + queued clear (car.post_fingerprint), KWP2000 framing
  dtc_ui.py             # service icon + Vehicle service page (ui.render_overlay / ui.pre_end_drawing)
  torque_params.toml    # per-platform lateral torque params
  bmw/
    values.py           # platforms, VIN detection, flags, CAN bus map, DBC map
    fingerprints.py     # empty fingerprints + dummy FW (forces VIN fuzzy match)
    interface.py        # CarInterface._get_params — flags, cruise type, delays
    carstate.py         # CAN parsing, resume-button SM, temps, fuel, offset
    fuel.py             # injected-fuel counter -> consumption (bmw_fuel)
    carcontroller.py    # DCC 0x194 stalk emulation + Ocelot steering
    bmwcan.py           # CAN message builders + checksums
    latcontroller.py    # custom lateral controller (see LATERAL_CONTROLLER.md)
    takeup.py           # free-play take-up, noise guard and contact learner for latcontroller.py
  dbc/
    bmw_e9x_e8x.dbc     # PT-CAN / F-CAN definitions
    ocelot_controls.dbc # stepper-servo definitions
  safety/
    bmw.h               # Panda safety model (C, safety id 37)
    build_firmware.sh   # panda firmware build in an external workspace
    tests/test_bmw.py   # safety suite, runs only in that workspace
  tests/                # plugin unit and integration tests
```

## Known issues / notes

- **`lagd` never converges** for this car (it correlates on
  `latcontrol_torque` telemetry the custom controller doesn't produce), so
  `lateralDelay.lateralDelay` is permanently pinned at `steerActuatorDelay + 0.2`.
  `steerActuatorDelay` is modeld's look-ahead knob: 0.4 → `lateralDelay` 0.6 s →
  modeld's `lat_action_t` 0.675 s. Route 4d9 (2026-10-12) tried 0.7, to match
  the measured straight-line loop delay (target → yaw 0.90–1.0 s, routes 4d4 and
  4d5), and was "hardly driveable": the model's own corrections overshot, about
  twice the sway-band oscillation. That 0.9–1.0 s is mostly rack stiction on small
  corrections, not a pure delay, so do not feed it to the model. The controller's
  own cadence is `CONTROL_HORIZON_S` (0.65 s) and does not follow it — see
  LATERAL_CONTROLLER.md §10 and §12.
- **The panda's speed-scaled torque limit is inert** (see *Panda safety*):
  `bmw.h` never updates `vehicle_speed`, so the limit is 12 Nm at every speed.
  Fixing it needs a firmware change with on-car validation.
- **`bmw.h` decodes `bmw_speed` wrongly.** It reads 0x1A0 `VehicleSpeed` as
  big-endian × 0.1; the DBC has it little-endian × 0.103. Only the UDS
  DTC-clear gate uses `bmw_speed`, next to `vehicle_moving`, whose bits are read
  correctly. Same firmware change.
- **DCC is the exercised cruise path.** NCC is wired but far less tested (the
  `Footnote` strings in `values.py` flag this). The ACC-module variants are not
  supported: recognised, cannot engage (see *Fingerprinting*).
- **A servo on CAN2 is detected only, not driven** (see *CAN bus layout*).
- **Hardware-dependent.** Steering needs the Ocelot stepper servo
  (`STEPPER_SERVO_CAN` flag); without it, only longitudinal/DCC is available.
