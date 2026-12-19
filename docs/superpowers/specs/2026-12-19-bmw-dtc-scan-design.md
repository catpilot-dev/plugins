# BMW E9x fault-code (DTC) scan at ignition-on — design

Date 2026-12-19. Status: user answers folded in 2026-12-19 (Ignore = per drive, default off + Driving-panel toggle, engine-running clear refusal OK); awaiting approval. Repos: plugins `rebase/v1.0` (bmw_e9x_e8x), catpilot `rebase/v1.0` (one card.py hook).

## Intent

The user wants to know, without plugging in INPA, when any module in the E90 has stored a fault. At each ignition-on the C3 reads the BMW
fault memories. If any module reports a code, a red "vehicle service" icon appears on the driving screen, left of the coolant/oil
temperature block. Tapping it opens a page listing each module and its BMW code numbers, with **Ignore** (back to the driving screen) and
**Clear** (erase the codes, after a confirmation). Clearing happens at the next ignition-on; the user cycles the ignition to apply it.

## Goals / non-goals / anti-goals

- Goals: scan every module on the car's INPA identification list once per ignition-on (BMW_E90 and BMW_E82 fingerprints; unknown
  addresses on other cars simply show "no reply"); show module + code + status byte; clear on request
  at the next start; never interfere with INPA when it is plugged in.
- Non-goals: code text (BMW's text tables are proprietary; numbers only), live data, polling while driving, an F/G-platform version.
- Anti-goals: any diagnostic transmit while the car moves; widening the panda's BMW safety TX list or reflashing the panda; delaying
  openpilot's readiness by more than ~3 s; a clear the user did not confirm.

## Facts it rests on (verified 2026-12-19, routes 5be/5bf/5c0/5c1)

- E9x modules speak KWP2000 with extended addressing. Request `0x6F1 [addr len SID ...]`, reply `0x600+addr [F1 PCI ...]`, multi-frame
  via ISO-TP with flow control `0x6F1 [addr 30 00 02]`. INPA's fault read: `[addr 04 18 02 FF FF]` → `[F1 02 58 00]` = 0 codes
  (DSC 0x29, DME 0x12 both answered from the PT-CAN, bus 0). With codes: `58 N` then N × (code hi, code lo, status).
- Clear is KWP `0x14 FF FF` → `54 FF FF` (not yet observed on this car; INPA's "clear fault memory" uses it).
- Modules (INPA ident, `~/Downloads/E90_Identification.pdf`): 00 JBBF, 01 MRS, 12 DME, 17 EKP, 18 EGS, 29 DSC, 3C CDC, 40 CAS, 41 DWA,
  50 SINE, 56 FZD, 60 KOMBI, 62 MOSTGW, 63 CCC, 64 PDC, 6D FAS, 72 FRM, 78 IHKA. Body-network modules answering a PT-CAN tester is unverified.
- Transmit permission: the panda's BMW safety allows only 0x194, 0x7E0/0x7DF and the servo. At ignition-on, pandad holds the panda in
  ELM327 safety (param 1) until `ControlsReady` and `CarParams` are set (after `FirmwareQueryDone`), so the hook point is inside the window; ELM327 allows 11-bit 0x600–0x6FF, 8-byte frames, i.e. `0x6F1`.
  (`selfdrive/pandad/panda_safety.cc`, `opendbc/safety/modes/elm327.h`, `selfdrive/car/card.py` `Car.__init__`.)

## Approaches considered

1. **Hold the start-up window (chosen by the user).** Scan inside card, after fingerprinting and before `FirmwareQueryDone`, while the
   panda is still in ELM327. No firmware change. Costs ~1–3 s of start-up; Clear is queued and runs at the next ignition-on.
2. Allow `0x6F1` in the panda's BMW safety code. Scan any time and Clear immediately, but needs a firmware rebuild + F4 panda flash and
   widens the transmit list on a moving car. Rejected.
3. Generic OBD-II mode 03 on 0x7DF/0x7E0. Allowed today but engine emission codes only. Rejected (too narrow).

## Design

### catpilot: one hook
`card.py`, in `Car.__init__` after `get_car(...)` and before `params.put_bool("FirmwareQueryDone", True)`:
`hooks.run('car.post_fingerprint', None, self.CI.CP, *self.can_callbacks)` — side-effect hook, result ignored, exceptions contained
like the other car hooks. Documented in catpilot `DESIGN.md` hook table; unit test in `selfdrive/plugins/tests` (fires once, with CP and
the callbacks, before FirmwareQueryDone). Not called when `CI` is passed in (replay/tests path).

### plugin: `bmw_e9x_e8x/dtc_scan.py` (callback for `car.post_fingerprint`)
- Runs only for the BMW E9x fingerprint; returns immediately otherwise.
- **Guards** (skip the scan, record the reason): vehicle moving (0x1A0 speed > 0.5 km/h in the CAN seen during the hook), foreign
  `0x6F1` traffic in a 300 ms listen (INPA attached), feature disabled by toggle (then no transmit and no `dtc.json` update).
- **Pending clear first**: if `data/dtc_clear_request.json` exists and the car is at standstill, send `[addr 03 14 FF FF]` to each listed
  module, record each reply (`54` = OK, `7F 14 xx` = refused, none = timeout), delete the request file.
- **Scan**: for each address in the module list, send `[addr 04 18 02 FF FF]`, handle ISO-TP (send flow control on a first frame),
  parse `58 N (hi lo st)×N`. Per-module timeout 150 ms; whole scan capped at 3 s; unanswered modules are listed as "no reply".
- Uses only the `can_recv` / `can_send` callbacks card passes (same sockets fingerprinting uses), bus 0.
- **Output**: `data/dtc.json` atomically written: scan time (GPS/monotonic), per module {address, name, codes [{code "5E20", status
  0xNN}], reply: ok | no_reply | refused}, skip reason if skipped, last clear results. Also logged with cloudlog for the rlog.

### plugin UI (`ui_overlay.py`, existing `ui.render_overlay` hook)
- Reads `data/dtc.json` when its mtime changes.
- **Icon**: vehicle-service icon left of the coolant/oil block, **always shown** (user, 2026-12-19), colour = state:
  **green** = scanned, no codes; **red** = ≥ 1 code; **yellow** = clear queued (overrides red/green); **grey** = no scan this start
  (skipped: moving, INPA attached, or not run yet; user approved grey 2026-12-19), the page gives the reason.
- Tapping a green or grey icon opens the same page with "No fault codes" / the skip reason and only **Ignore**.
- **Tap icon** → modal page over the onroad view: title, scan time, rows "DSC (0x29)  5E20  status 0x24", a line listing modules that
  did not reply, and buttons **Ignore** and **Clear**.
- **Ignore** = Back without action (user, 2026-12-19): closes the page for this drive only; nothing is remembered, the next start
  re-scans and the icon shows the fresh state. The icon stays visible (it is the only way back to the list).
- **Clear** → confirmation ("Clear fault codes in N modules at the next ignition-on?") → writes `data/dtc_clear_request.json` with the
  module list; **the icon turns yellow** (user, 2026-12-19: yellow = clear command queued) and the page shows "Clear pending — cycle
  the ignition". The icon stays yellow while `data/dtc_clear_request.json` exists, across drives, until the next start executes it.
  Only offered at standstill.
- After the next start, the page shows the clear results and the fresh scan; a code that returns immediately is a live fault.
- Toggle in the Driving panel (BMW `ui.vehicle_settings` row): "Fault code scan at start", **default off** (user, 2026-12-19:
  ships in the public plugin, off by default). Off = no transmit at all, icon hidden.

## Constraints

- No transmit outside the ELM327 window; nothing changes in `safety/bmw.h`; no panda flash.
- Start-up delay ≤ 3 s worst case; typical target ≤ 1.5 s.
- UI imports lazy; no blocking I/O in the render path beyond a stat + small JSON read on change.
- Clear only on explicit user confirmation, only at standstill, only to modules that reported codes.

## Build order (PM call after the builder check)

The C3 has never transmitted `0x6F1` itself; all evidence is INPA's frames forwarded onto the PT-CAN by the gateway. The modules cannot
tell who put a frame on the PT-CAN, so a C3-sent request should be answered the same way, but it is unproven. The plan therefore stages:
(1) catpilot hook + scan writing `dtc.json` and cloudlog only, no UI, deployed and checked on one ignition-on (no drive needed: parked
key-on); (2) the clear path, checked the same way with a code present or a harmless module; (3) the UI.

## Clear refusals (PM call)

DME/EGS may refuse `14 FF FF` with the engine running (`7F 14 22`, conditions not correct). A refused or unanswered clear keeps that
module in the request file (icon stays yellow) and the page says why; the hint reads "switch the ignition on without starting the
engine (START without the brake) to apply". Ignition off/on restarts card (onroad → offroad → onroad), as every drive does today.

## Risks

- Body-network modules may not answer a PT-CAN tester → shown as "no reply"; acceptable.
- A module may answer `18` with a different status-mask behaviour → codes still listed with raw status.
- Clearing DSC/DME codes also clears readiness/adaptation-related flags on some ECUs — expected behaviour of INPA's clear too; the
  confirmation text says so.
- If card's start-up path changes upstream, the hook moves with it (documented hook point).

## Left to the builder

Icon asset and exact layout, ISO-TP helper reuse (opendbc `isotp`/`uds` helpers vs a small local one), module-name table source,
test fixtures (recorded 5be frames for the empty-reply case; synthetic frames for N ≥ 1 and multi-frame).

## Gate-1 revisions (Director REVISE, 2026-12-19)

- Standstill is re-checked before every transmitted frame (not only in the listen); a drive-off aborts the hook and keeps the clear queued.
- Replies are taken from bus src 0 only (bus 2 mirrors PT-CAN during ELM327; own TX echoes as src 128/192).
- Green needs at least one module that answered; zero answers = grey "no module answered".
- Clear: each module's codes are read and recorded right before `14`; the request file stores the confirmed codes and is validated;
  `7F 14 78` (response pending) waits up to 1.0 s; toggle-off deletes a queued clear.
- User answers 2026-12-19: (1) no clear over codes the user has not seen: a module whose read just before the clear shows a new code
  is not cleared and shows red; all diagnostics happen only in the ignition-on ELM327 window. (2) No Cancel for a queued clear: a code
  that returns at the next ignition-on is a persistent fault needing real service. (3) The fault page opens on demand by tapping the
  icon, only when the car is stopped; since it hides alerts it closes itself on drive-off or after 10 s while onroad (PM call).

## Icon simplification (user, 2026-12-19, supersedes the colour list above)
No icon when there are no codes (and when not scanned / interrupted / no answer); red = at least one code; yellow = clear queued.

## Page overflow (user, 2026-12-19)
Accepted: the page shows about 6 codes; modules that do not fit are not cleared from the C3. With more codes the user diagnoses with INPA/ISTA. No paging.
