# Automatic lane change after three blinks

**Goal:** a toggle in the Driving panel. When it is on, a lane change starts by itself after three blinks, without the steering-wheel button.
User, 2026-12-23: "please add a toggle in Driving Panel, allowing automatic lane change after 3 blinks. Right now, I have to
confirm it by pressing steering button." The user approved the build with its
limits on 2026-12-23 ("yes, build the Auto Lane Change toggle"); deploying needs its own go.
**Hard requirement (user, same message: "required by traffic law for at least three flashes before changing the lane"):** the automatic start is
never earlier than the end of the third flash, 1.92 s after the first frame.

**Base:** plugins `rebase/v1.0` f27e781 + docs, catpilot `rebase/v1.0` 5bb733aa46. Independent of the exit slowdown (no shared files).
**Study:** `rebase_v10/auto_lc/` (`ext.py`, `study.py`; routes 5cb, 5e7, 5e9, 5eb, 5ed, 5ef, 5f0).

## How it works today
- `desire_helper.py` (in modeld, 20 Hz): blinker on at >= 32 km/h -> `preLaneChange`; the button press (published as
  `steeringPressed` + signed `steeringTorque`, `bmw/carstate.py`) -> `laneChangeStarting`.
- Blink timing on the CAN bus (0x1F6, 205 signals): one frame per blink period of 0.64 s. The first frame still has the "idle" bit set, so
  `carState` shows the blinker **0.65 s after** the first frame. A flick is 5 frames, over 3.1 s after the first one (192 of 205); a held
  signal goes on longer. The two cannot be told apart earlier. The user has coded the car to 5 flashes per flick
  (2026-12-23), so one frame = one flash and the trigger is the end of the third flash. With the usual coding of 3 flashes the signal would end
  about when the trigger comes: on such a car the feature may not start.
- 182 signals with steering control on at >= 32 km/h: the button was pressed in 178, a median 0.1 s after the blinker came on, never
  later than 1.9 s. Not pressed: 4 (two at 43 km/h, one at 75, one at 89).
- **The E90 has no blind-spot sensor.** openpilot's blind-spot check never sees anything on this car, today and with this change.

## Change
1. **catpilot, `desire_helper.py`: one hook, `desire.lane_change_confirm`.** In `update()`, every call:
   `auto = hooks.run('desire.lane_change_confirm', False, carstate, lateral_active)`; in `preLaneChange` the change starts on
   `(torque_applied or auto is True) and not blindspot_detected`. Any error or no plugin = False = stock. One call in `__init__` with
   `lateral_active=False` loads the plugins before the first frame.
   The hook is used instead of a faked button press because `steeringPressed` also counts as driver activity for driver
   monitoring, lateral learning and the lateral controller.
2. **bmw plugin, new `auto_lane_change.py`, class `AutoLaneChange`** (pure; counts calls at 20 Hz):
   `update(enabled, left, right, v_ego, brake, lateral_active) -> bool`
   - The count starts when exactly one blinker comes on in `carState` while steering control is active. True once, `AUTO_AFTER_S = 1.28` s
     later = three blink periods after the first frame, **about 1.9 s after the flick**, if the same blinker was on without a gap, steering
     control was active throughout, the brake was not pressed, and v >= 50 km/h at that moment.
   - Once per signal: a held signal does not start a second change; the button still does.
   - Both blinkers on, the other blinker, blinker off, brake or steering control off cancels until the next signal.
   - **A signal to the other side within 3 s of the end of the last one never starts by itself**, with or without a gap: pushing the stalk too
     far when cancelling must not send the car the other way. The button works. (No such signal within 5 s in the seven drives.)
   - The brake is the pedal: during 126 min of openpilot speed control it read pressed in 9 of 37860 samples, 3 of 1618 while slowing
     harder than 0.6 m/s2. Cruise braking does not block the feature.
   - Dropped model frames only make it later, never earlier.
3. **Toggle** "Auto Lane Change" in the BMW rows of the Driving panel (`ui.vehicle_settings`), file `data/AutoLaneChange`, **off by default**:
   "Start the lane change by itself after three blinks, from 50 km/h. The car does not check the next lane: look before you signal.
   To cancel before it starts, push the stalk the other way or brake. After that, only steering stops it." Read about once a second, so it works at once.
4. The button works as today, before and after the three blinks, also below 50 km/h.

Not changed: lateral control, lane-change length, blinker handling, the alert text "Steer Left to Start Lane Change Once Safe".

## Effect on the logged signals
178 of 182 were confirmed anyway; without the button they start about 1.2 s later than now. 25 of the 178 were below 50 km/h and keep
needing the button. Lane changes that did not run in the log and would start (seconds into the
route): 5e7 +945 at 89 km/h and 5eb +862 at 75 (no button); 5cb +264, 5ef +1484 (button pressed, no change started); 5f0 +373 does
not, the brake was on. 5e9 +1323 and
5ef +398 started only after a second press and would start on the first signal; 5ef +398 is at 50 km/h, right on the floor: either outcome is fine.

## Risks and limits
- **Nothing checks the next lane.** The driver has about 1.9 s from the flick to cancel; once the change has started, only
  steering against it stops it, the brake does not (stock behaviour).
- A signal for something else (a turn, pulling out, a warning to others) at >= 50 km/h starts a lane change if there is a lane to go to.
- Signalling for an exit also starts a lane change; with the exit slowdown the car also eases off then.
- **modeld loads the plugins**, also with the toggle off: today it loads none. The first `hooks.run` imports all hook modules of the
  installed plugins, two of them with raylib. It did so on the 0.11 base from May to November 2026, not on 1.0. The toggle does not
  undo this: the way back is the previous catpilot commit and a reboot.
- About 4 % of lane changes break off half-way (known 0.11.2 issue, on hold); not changed.

## Tasks
- [ ] **1 Engineer, test first, catpilot:** the hook. Without a plugin and with a failing plugin the state sequence equals stock for button,
  no button, blind spot, low speed; `True` starts in the blinker's direction and does nothing outside `preLaneChange`, with a blind spot or
  without steering control; non-bool = stock. The warm-up call in `__init__` passes an empty `car.CarState`. Hook tables in DESIGN.md.
- [ ] **2 Engineer, test first, plugins:** `AutoLaneChange` (each condition at its boundary: 1.25 / 1.30 s, 49.9 / 50 km/h, brake for one frame,
  hazard lights, switched side without a gap and after 0.5 / 2.9 / 3.1 s, blinker already on when steering control starts, held signal, two flicks in a row, NaN speed), the
  hook function, the toggle, `plugin.json`, README, `docs/HOOK_INTEGRATION_POINTS.md`.
- [ ] **3 Engineer:** real `DesireHelper` + real hook on the logged signals (carState and latActive at the model's rate; add brake). Expected set,
  written down before the run: one blinker on through the trigger, steering control on throughout, no brake, >= 50 km/h. Pass: (a) toggle
  off = identical to stock; (b) toggle on, buttons removed = every signal of the set starts 1.25-1.40 s after the blinker in `carState` and no other,
  each non-start listed with its reason; (c) toggle on with the logged buttons = no start that stock did not have, except the ones
  listed above.
- [ ] **4 PM:** both suites, own replay, hook time per call (< 0.1 ms on the laptop), `DesireHelper()` with the real plugin set in a fresh process:
  load time and memory with and without the plugin set, no logged exception. Render of the Driving panel.
- [ ] **5 Director gate 2, report, ask before deploy** (catpilot change: needs a reboot).

## After deploy
1. **Parked, toggle off:** modeld runs, frame drops and model execution time as before, `deviceState.memoryUsagePercent`
   noted before and after (alert above 90), modeld's start time noted. Its log shows `registered hook 'desire.lane_change_confirm'` and neither
   `Failed to load plugin` nor `hooks:` exceptions. Otherwise roll back.
2. **Parked, ignition on:** flick, then cancel with the stalk, twice; replay the log through
   `AutoLaneChange`. A pattern the rules do not cover stops the road check until it is fixed. The first cancel is not tried at speed.
3. **Road, clear lanes, >= 50 km/h:** 10 lane changes without the button, each starts about 2 s after the flick. One cancel with the stalk,
   one with the brake. Toggle off: a flick alone must not start a change.

**Turn the toggle off** if a change starts without a signal, to the wrong side, or after a cancel. Record `desire_helper.py` as patched in
`REBASE_LEDGER_v1.0.md`.

## As built (branch `auto-lane-change` in both repos, 2026-12-23)
- Replay (`rebase_v10/auto_lc/replay.py`, real `DesireHelper` and plugin): toggle off = 0 frames different from stock; toggle on without the
  buttons = 150 of 150 expected signals start once, to the right side, 1.98-2.04 s after the first CAN frame, no other start; the
  other 55 did not start (below 50 km/h, brake, or steering control off when the signal began).
- Cost in modeld, fresh process on the laptop, all plugins (`load_in_modeld.py`): 0.8 s once in `DesireHelper()`, +72 MB, one more open file, no
  thread, nothing logged. Per update 19-22 us instead of 8, slowest of 20000 calls 0.34 ms. **To be measured on the C3 while parked.**
- Left open on purpose: if a change started with the button breaks off before the third flash has ended (never in 144 cases), the automatic
  start begins it again to the same side.
- `plugins/tests/test_manifests_v1_0.py` needs the catpilot part: merge catpilot first.
- `carstate.py` hides the first frame of a signal by two conditions (Active 0, Idle 1); either one is enough. `TestBlinkerDecoding` fails when both
  are gone. It runs only with the catpilot interpreter.
