# Automatic lane change after three blinks

**Goal:** a toggle in the Driving panel. When it is on, a lane change starts by itself after three blinks, without the steering-wheel button.
User, 2026-12-23: "please add a toggle in Driving Panel, allowing automatic lane change after 3 blinks. Right now, I have to
confirm it by pressing steering button." Building starts after Director gate 1 and the user's go; deploying needs its own go.

**Base:** plugins `rebase/v1.0` f27e781 + docs, catpilot `rebase/v1.0` 5bb733aa46. Independent of the exit slowdown (no shared files).
**Study:** `rebase_v10/auto_lc/` (`ext.py`, `study.py`; routes 5cb, 5e7, 5e9, 5eb, 5ed, 5ef, 5f0).

## How it works today
- `desire_helper.py` (in modeld, 20 Hz): blinker on at >= 32 km/h -> `preLaneChange`; the button press (published as
  `steeringPressed` + signed `steeringTorque`, `bmw/carstate.py`) -> `laneChangeStarting`.
- A flick of the stalk blinks for 2.48 s: 4 periods of 0.64 s (192 of 204 signals on the CAN bus). A held signal goes on longer;
  the car's message does not tell the two apart before 2.48 s.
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
   - The count starts when exactly one blinker comes on while steering control is active. True once, at 1.92 s (three full blink
     periods), if the same blinker was on without a gap, steering control was active throughout, the brake was not pressed, and
     v >= 50 km/h at that moment.
   - Once per signal: a held signal does not start a second change; the button still does.
   - Both blinkers on, the other blinker, blinker off, brake or steering control off cancels until the next signal.
   - Dropped model frames only make it later, never earlier.
3. **Toggle** "Auto Lane Change" in the BMW rows of the Driving panel (`ui.vehicle_settings`), file `data/AutoLaneChange`, **off by default**:
   "Start the lane change by itself after three blinks, from 50 km/h. The car does not check the next lane: look before you signal.
   Push the stalk the other way or brake to cancel." Read about once a second, so it works at once.
4. The button works as today, before and after the three blinks, also below 50 km/h.

Not changed: lateral control, lane-change length, blinker handling, the alert text "Steer Left to Start Lane Change Once Safe".

## Effect on the logged signals
178 of 182 were confirmed anyway; with the toggle on, those changes start about 1.8 s later if the button is not used. The two
unconfirmed signals at >= 50 km/h (5e7 at 89, 5eb at 75) would have started a lane change; the two at 43 would not. 25 of the 178 were
below 50 km/h and keep needing the button.

## Risks and limits
- **Nothing checks the next lane.** The driver has about 1.9 s from the flick to cancel; once the change has started, it stops only by
  taking over (stock behaviour).
- A signal for something else (a turn, pulling out, a warning to others) at >= 50 km/h starts a lane change if there is a lane to go to.
- Signalling for an exit also starts a lane change; with the exit slowdown the car also eases off then.
- About 4 % of lane changes break off half-way (known 0.11.2 issue, on hold); not changed.

## Tasks
- [ ] **1 Engineer, test first, catpilot:** the hook. Without a plugin and with a failing plugin the state sequence equals stock for button,
  no button, blind spot, low speed; `True` starts in the blinker's direction; non-bool = stock. Hook tables in DESIGN.md.
- [ ] **2 Engineer, test first, plugins:** `AutoLaneChange` (each condition at its boundary: 1.85 / 1.92 s, 49.9 / 50 km/h, brake for one frame,
  hazard lights, switched side, blinker already on when steering control starts, held signal, two flicks in a row, NaN speed), the
  hook function, the toggle, `plugin.json`, README, `docs/HOOK_INTEGRATION_POINTS.md`.
- [ ] **3 Engineer:** real `DesireHelper` + real hook on the logged signals (carState and latActive at the model's rate): toggle off = identical
  to stock; toggle on without the button = starts at 1.9-2.0 s where expected.
- [ ] **4 PM:** both suites, own replay, hook time per call (< 0.1 ms on the laptop), render of the Driving panel.
- [ ] **5 Director gate 2, report, ask before deploy** (catpilot change: needs a reboot).

## Road check after deploy
Toggle on, 10 lane changes at >= 50 km/h on a clear road, no button: each starts about 2 s after the flick. Once: cancel with the stalk;
once: cancel with the brake. Then toggle off: a flick alone must not start a change. **Turn the toggle off** if a change starts
without a signal, to the wrong side, or after a cancel.
