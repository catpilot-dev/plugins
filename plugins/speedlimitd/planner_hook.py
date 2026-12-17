import math
import time

from openpilot.common.constants import CV

# The offset tiers live in max_rule (shared with the daemon's MAX). The plugin
# dir is on sys.path on the device; the package form is the dev/test layout.
try:
  from max_rule import offset_percent as _effective_offset_percent
except ImportError:
  from plugins.speedlimitd.max_rule import offset_percent as _effective_offset_percent

# Lead vehicle override: if lead is traveling above the speed limit,
# the OSM/inferred limit is likely wrong — skip capping until lead slows down.
# Applies to EVERY non-safety confirmed source, guessed (source 2) limits
# included (2026-11-12, route 538: a lane-count guess of 40 pulled the car
# 83 -> 50 km/h behind a lead that ran 50-63). Half of the measured qualifying
# episodes are one-to-five-tick spikes, so the override is debounced: ON after
# LEAD_OVERRIDE_ENTER_S of continuous qualifying ticks, OFF after
# LEAD_OVERRIDE_HOLD_S without one. Release re-anchors the ceiling once at the
# car's speed (no step below v_ego). While ON the output is bounded by the
# daemon's `safetyCap` (the lowest safety-class candidate, published even when a
# guessed limit is lower than it), so a fast lead still never lifts a curve cap
# (route 2fd). The same `safetyCap` also bounds the capped / not_binding path
# (2026-11-12 follow-up, see "Safety-cap bound" in on_v_cruise): a cap above a
# guessed limit used to be enforced by nothing outside the override.
# A safety-capped tick or a gas press clears the override at once;
# a gas floor still held AFTER release no longer blocks it (route 538 seg 19: the
# floor kept it off for 6 s behind a lead at 63-67 against a target of 46).
# The trigger is relative to the ENFORCED target (limit + offset), with hysteresis
# (2026-11-12 replay, route 538): the old limit x 1.10 sat at or under the target
# (limit x 1.15 below 80 km/h, x 1.10 from 80), so under a guessed 80 (target 88,
# car at 88) a lead hovering at 86-92 flipped the override up to 6 times a minute.
# Enter (debounce runs) above target x (1 + LEAD_ENTER_MARGIN); once ON a tick
# keeps it alive above target x (1 + LEAD_STAY_MARGIN).
LEAD_ENTER_MARGIN = 0.05
LEAD_STAY_MARGIN = 0.0
LEAD_OVERRIDE_ENTER_S = 0.5  # s of continuous qualifying ticks before it turns ON
LEAD_OVERRIDE_HOLD_S = 1.0   # s since the last qualifying tick before it turns OFF

# Driver-intent speed-limit enforcement. speedlimitd assists but never fights
# the driver: a limit change may slow or hold the car but never speed it up, and
# it never brakes below current speed except for a real, un-overridden reduction.
# Inferred (road-type, source==2) limits jitter downward when lane lines get
# faint; a "hold floor" (always <= v_ego) rejects those spurious drops, and the
# gas pedal suspends enforcement entirely and holds the driver's speed on
# release. The cap is enforced directly — DCC comfort-limits the deceleration
# (no artificial ramp). See
# docs/superpowers/specs/2026-07-10-speedlimitd-driver-intent-enforcement-design.md
SOURCE_ROAD_TYPE_INFERENCE = 2  # _sl_data['source'] value for inferred limits

# --- Jerk-limited allowed-speed ceiling ---
# The enforced target does not jump between limits; it slides under a
# trapezoidal acceleration profile so both its value and its slope are
# continuous. Setpoint GAP is what drives DCC deceleration on this car
# (corr +0.746), so a step change in the target is a brake spike — three of
# them for an 80 -> 40 drop under the old fixed-time ladder.
# Only the DESCENT is shaped. A rising limit is a release, not a manoeuvre —
# the hook only ever lowers v_cruise, so handing the ceiling straight to a
# higher target just stops capping, and DCC's own ~+0.5 m/s² envelope shapes
# the acceleration from there. Ramping the release only delayed it.
CEIL_A_DOWN = 0.5    # m/s²  peak descent rate — deliberately gentler than
                     #       speedlimitd's COMFORT_BRAKE (0.8), so the comfort ramp
                     #       is always the gentler of the two and a safety cap
                     #       still wins simply by being steeper
CEIL_J_DOWN = 0.5    # m/s³  jerk limit on the descent
CEIL_DT_MAX = 0.2    # s     dt clamp (plannerd ticks at DT_MDL = 0.05)

# Exit intent: a right blinker shortly BEFORE a lower guess on a named road
# releases the baseline floor (see the block in on_v_cruise).
EXIT_INTENT_S = 5.0   # s  look-back from the first masked tick for a right blinker:
                      #    covers a lane change into an exit (53a: 3.2 s, 537: 2.2 s
                      #    between blinker and drop) yet not a lane change long past
EXIT_CONFIRM_S = 1.0  # s  the lower guess must hold this long before the release,
                      #    so a one-second lane-count dip never lets go of the floor

_sl_sub = None
_sl_data = None
_sl_data_t = None   # monotonic time the latest speedLimitState arrived

# Enforcement state.
_baseline_ms = None   # inferred running-max target on the current road (floor)
_gas_floor_ms = None  # driver-override hold floor (all sources), set post gas
_road_id = ''         # last non-empty OSM road identity
_ceiling_ms = None    # jerk-limited allowed-speed ceiling (m/s); None = uninitialised
_ceiling_rate = 0.0   # its current slope (m/s², signed)
_last_t = None        # monotonic timestamp of the last ceiling advance
_prev_target_ms = None  # previous tick's raw target, to detect a fresh drop
_floor_held_ms = None   # output the previous tick held ABOVE the ceiling via a floor

# Exit-intent state (baseline-floor release).
_right_blink_t = None   # monotonic time of the last tick with the RIGHT blinker alone
_masked_since = None    # monotonic time the guess first fell below the baseline on this road
_exit_intent = False    # right blinker within EXIT_INTENT_S before `_masked_since` (latched)

# Lead-override state (separate from the floors: _floor_held_ms keeps its meaning).
_lead_q_s = 0.0          # continuous qualifying time (s)
_lead_on = False         # override active (entered the debounce, not yet released)
_lead_last_q_t = None    # monotonic time of the last qualifying tick
_lead_held_ms = None     # v_ego on the last tick the override was ON

# Enforcement telemetry. The daemon publishes what the LIMIT is; without this
# the enforcement side — ceiling, anchor, floors, whether the cap even bound —
# is invisible in the rlog, and a drive can only be analysed by inferring from
# longitudinalPlan.aTarget, which is the MPC output with lead-following mixed
# in. bus_logger auto-discovers topics from /tmp/plugin_bus/, so this needs no
# registration; entries land in pluginBusLog.
_pub = None
_pub_ok = True


def _publish(telem):
  """Best-effort telemetry. Never raises into the planner's hot path."""
  global _pub, _pub_ok
  if not _pub_ok:
    return
  if _pub is None:
    try:
      from openpilot.selfdrive.plugins.plugin_bus import PluginPub
      _pub = PluginPub('speedLimitEnforce')
    except Exception:
      _pub_ok = False   # no bus here (tests, bench) — stop trying
      return
  try:
    _pub.send(telem)
  except Exception:
    pass              # a dropped sample must never disturb enforcement


def _get_sl_data():
  """Update _sl_data from plugin bus if available."""
  global _sl_sub, _sl_data, _sl_data_t
  import os
  _sl_socket_path = '/tmp/plugin_bus/speedLimitState'

  # Recreate sub if socket was recycled (speedlimitd restart deletes + rebinds)
  if _sl_sub is not None and not os.path.exists(_sl_socket_path):
    try:
      _sl_sub.close()
    except Exception:
      pass
    _sl_sub = None

  if _sl_sub is None and os.path.exists(_sl_socket_path):
    try:
      from openpilot.selfdrive.plugins.plugin_bus import PluginSub
      _sl_sub = PluginSub(['speedLimitState'])
    except Exception:
      return
  if _sl_sub is None:
    return
  try:
    msg = _sl_sub.drain('speedLimitState')
    if msg is not None and isinstance(msg, tuple) and len(msg) == 2:
      _, _sl_data = msg
      _sl_data_t = time.monotonic()
  except Exception:
    pass


def _advance_ceiling(ceiling_ms, rate_ms2, target_ms, dt):
  """Advance the allowed-speed ceiling one tick toward target_ms.

  Returns (ceiling_ms, rate_ms2). A pure function of its arguments and the
  CEIL_* constants — no vehicle state, no clock — so the trajectory for a
  given limit change is always the same.

  A RISING target is applied at once: the hook only ever lowers v_cruise, so
  raising the ceiling merely stops capping, and DCC's own acceleration
  envelope shapes what follows. Only the descent is shaped, under a
  trapezoidal profile: the slope ramps in at the jerk limit, holds at the
  peak, then ramps back out so the ceiling arrives with zero slope. Every tick
  changes the slope by at most CEIL_J_DOWN·dt, including the last one — an
  arrival that zeroes a leftover slope is itself the brake spike this profile
  exists to remove.
  """
  err = target_ms - ceiling_ms
  if err >= 0.0:
    return target_ms, 0.0
  if dt <= 0.0:
    return ceiling_ms, rate_ms2

  dj = CEIL_J_DOWN * dt

  # The fastest slope we may still carry and bleed to zero inside the error
  # that will remain AFTER this tick's travel. Budgeting against the error we
  # have *now* is optimistic by one tick, and the shortfall compounds: the
  # bleed starts late, and the ceiling lands on the target with slope still on
  # it (measured: −0.15 m/s² left at arrival, 6× the jerk step).
  reach = math.sqrt(2.0 * CEIL_J_DOWN * max(0.0, -err - abs(rate_ms2) * dt))
  want = -min(CEIL_A_DOWN, reach)

  rate_ms2 += max(-dj, min(dj, want - rate_ms2))
  ceiling_ms += rate_ms2 * dt

  # Discrete integration can still step past the target. Pin the value there
  # and let the slope bleed out over the following ticks rather than zeroing
  # it outright.
  if ceiling_ms <= target_ms:
    ceiling_ms = target_ms
    if abs(rate_ms2) <= dj:
      rate_ms2 = 0.0
  return ceiling_ms, rate_ms2


def _lead_kph(sm) -> float:
  """leadOne speed in km/h when a lead is present, else 0.0. Never raises.
  0.11.2 renamed LeadData.status to `present` (upstream #38339); the old name
  raises and the except below would silently disable the override."""
  try:
    lead = sm['radarState'].leadOne
    if not lead.present:
      return 0.0
    return float(lead.vLead * CV.MS_TO_KPH)
  except Exception:
    return 0.0


def _clear_lead():
  global _lead_q_s, _lead_on, _lead_last_q_t, _lead_held_ms
  _lead_q_s = 0.0
  _lead_on = False
  _lead_last_q_t = None
  _lead_held_ms = None


def _gas_pressed(sm) -> bool:
  try:
    return bool(sm['carState'].gasPressed)
  except Exception:
    return False


def _reset_all():
  """Clear the floors and the ceiling (road identity is kept across brief
  invalid limits). Clearing the ceiling means the next valid limit is applied
  immediately rather than ramped from a stale value."""
  global _baseline_ms, _gas_floor_ms, _ceiling_ms, _ceiling_rate, _last_t
  global _prev_target_ms, _floor_held_ms, _masked_since, _exit_intent
  _clear_lead()
  _masked_since = None
  _exit_intent = False
  _baseline_ms = None
  _gas_floor_ms = None
  _floor_held_ms = None
  _ceiling_ms = None
  _ceiling_rate = 0.0
  _last_t = None
  _prev_target_ms = None


def on_v_cruise(v_cruise, v_ego, sm):
  global _baseline_ms, _gas_floor_ms, _road_id, _ceiling_ms, _ceiling_rate, _last_t
  global _prev_target_ms, _floor_held_ms
  global _right_blink_t, _masked_since, _exit_intent
  global _lead_q_s, _lead_on, _lead_last_q_t, _lead_held_ms

  KPH = CV.MS_TO_KPH
  tl = {'state': 'no_data', 'vEgo': round(v_ego * KPH, 1),
        'vCruiseIn': round(v_cruise * KPH, 1), 'vCruiseOut': round(v_cruise * KPH, 1),
        'limit': 0, 'target': 0.0, 'ceiling': 0.0, 'ceilingRate': 0.0,
        'source': None, 'safetyCapped': False, 'anchored': False,
        'anchorFrom': 0.0, 'anchorTo': 0.0,
        'baselineFloor': 0.0, 'gasFloor': 0.0, 'capActive': False,
        'leadKph': round(_lead_kph(sm), 1), 'safetyCap': 0, 'safetyBound': False,
        'exitRelease': False}

  def _emit(out, state):
    tl['state'] = state
    tl['vCruiseOut'] = round(out * KPH, 1)
    tl['capActive'] = out < v_cruise - 1e-9
    if _ceiling_ms is not None:
      tl['ceiling'] = round(_ceiling_ms * KPH, 2)
      tl['ceilingRate'] = round(_ceiling_rate, 3)
    tl['baselineFloor'] = round(_baseline_ms * KPH, 1) if _baseline_ms is not None else 0.0
    tl['gasFloor'] = round(_gas_floor_ms * KPH, 1) if _gas_floor_ms is not None else 0.0
    _publish(tl)
    return out

  _get_sl_data()  # update from plugin bus
  if _sl_data is None:
    _reset_all()
    return _emit(v_cruise, 'no_data')

  confirmed = _sl_data.get('confirmed', False)
  speed_limit = _sl_data.get('speedLimit', 0)
  if not (confirmed and speed_limit > 0):
    _reset_all()
    return _emit(v_cruise, 'unconfirmed' if not confirmed else 'no_limit')

  safety_capped = _sl_data.get('safetyCapped', True)
  source = _sl_data.get('source')
  road_id = _sl_data.get('roadName') or _sl_data.get('wayRef') or ''
  inferred = (source == SOURCE_ROAD_TYPE_INFERENCE and not safety_capped)

  offset_pct = 0 if safety_capped else _effective_offset_percent(speed_limit)
  target_ms = speed_limit * (1 + offset_pct / 100.0) * CV.KPH_TO_MS
  # safetyCap (km/h) from the daemon; None = an older daemon without the field,
  # in which case the override fails closed (nothing qualifies).
  safety_cap_kph = _sl_data.get('safetyCap')
  safety_cap_ms = (safety_cap_kph or 0) / 3.6
  tl.update(safetyCap=int(safety_cap_kph or 0))
  tl.update(limit=speed_limit, source=source, safetyCapped=bool(safety_capped),
            target=round(target_ms * KPH, 2))

  # New (non-empty) road: drop carried floors. A transient empty road_id (OSM
  # tile gap on the same road) is NOT a change.
  if road_id != '' and road_id != _road_id:
    _road_id = road_id
    _baseline_ms = None
    _gas_floor_ms = None
    _masked_since = None
    _exit_intent = False

  # Advance the jerk-limited ceiling toward the target. This runs before the
  # gas early-return on purpose: the ceiling is a pure function of the limit,
  # so a gas hold must not freeze it — the gas FLOOR is what suspends
  # enforcement. Safety caps assign the target directly; a tightening curve
  # cannot wait out a 24 s ramp.
  now = time.monotonic()
  prev_t = _last_t
  if _ceiling_ms is None or safety_capped:
    _ceiling_ms, _ceiling_rate = target_ms, 0.0
  else:
    # A FRESH drop anchors the ceiling to where the car actually is. Starting
    # every descent at the old limit + offset meant the ceiling spent seconds
    # in dead air above the car before the cap reached it and anything
    # happened — on 80 -> 40 at 55 km/h, ~20 s and ~300 m into the 40 zone.
    # This is a step in the CAP, not in the setpoint GAP: clamping 88 -> 55
    # while the car is doing 55 leaves zero error, so there is nothing for DCC
    # to react to. Never below the new target (that would drag the driver down
    # and hold them there) and never upward (min).
    #
    # Fires only on the tick the target drops — re-anchoring every tick would
    # ratchet the cap down with a decelerating car. It costs the ceiling's
    # pure-function property at exactly one instant; the ramp is a pure
    # function of the limit from there on.
    if _prev_target_ms is not None and target_ms < _prev_target_ms - 1e-9:
      anchored = min(_ceiling_ms, max(v_ego, target_ms))
      if anchored < _ceiling_ms:
        tl.update(anchored=True, anchorFrom=round(_ceiling_ms * KPH, 2),
                  anchorTo=round(anchored * KPH, 2))
        _ceiling_ms, _ceiling_rate = anchored, 0.0
    dt = min(max(now - _last_t, 0.0), CEIL_DT_MAX) if _last_t is not None else 0.0
    _ceiling_ms, _ceiling_rate = _advance_ceiling(_ceiling_ms, _ceiling_rate, target_ms, dt)
  _last_t = now
  _prev_target_ms = target_ms

  # Right-blinker stamp for the exit-intent release below. After the ceiling
  # advance and BEFORE the gas early-return, so a blinker during a gas press
  # counts. Hazards set both bits and are not an exit signal; a missing
  # carState or attribute counts as no blinker.
  try:
    cs = sm['carState']
    if cs.rightBlinker and not cs.leftBlinker:
      _right_blink_t = now
  except Exception:
    pass

  # Gas pedal: universal suspend (all sources, incl. safety caps). Raise the
  # hold floor to current speed so enforcement resumes from here on release.
  if _gas_pressed(sm):
    _gas_floor_ms = v_ego
    _floor_held_ms = None
    _masked_since = None   # the driver is in control; the window restarts after
    _exit_intent = False
    _clear_lead()   # the gas floor owns the release from here
    return _emit(v_cruise, 'gas')

  # Ratchet the gas floor down with the driver; clear once eased to the limit.
  if _gas_floor_ms is not None:
    _gas_floor_ms = min(_gas_floor_ms, v_ego)
    if _gas_floor_ms <= target_ms:
      _gas_floor_ms = None

  # Baseline (road-continuity) floor — inferred limits only, and only when we
  # actually have an OSM road identity. Without one (unnamed ramp/link, e.g. an
  # interchange motorway_link) we can't assert "same road", so the hold is
  # invalid — let the inferred/vision cap control and slow the car instead.
  #
  # Exit intent. The floor's running max never decays on a named road, so an
  # exit whose lane-count guess drops (route 53a seg 52-53, 537 seg 10: the
  # 金海高架路 exit, guess 80 -> 40 at 86 km/h) was held at v_ego for 8-13 s
  # until the curve cap arrived. A RIGHT blinker within EXIT_INTENT_S before the
  # first masked tick (target below the baseline by more than 0.3 km/h), with the
  # lower guess held EXIT_CONFIRM_S, releases the baseline to the new target.
  # Left blinkers, hazards, none, a blinker that starts after the drop and a
  # short dip keep the hold (a left blinker preceded the 11 s lane-line fade,
  # 538 seg 39). The intent is latched on the first masked tick, so a blinker
  # that starts later cannot trigger it. The window clears on a gas press, a
  # road change, _reset_all, any tick this block does not run, and when the
  # guess is no longer masked.
  # The re-anchor runs HERE, not in the floor-release block below: a held gas
  # floor under v_ego keeps that block from firing, and the output would drop
  # to the gas floor in one tick (hold-out 517 s7, 530 s25).
  baseline_floor = None
  if inferred and road_id != '':
    if _baseline_ms is not None and target_ms < _baseline_ms - 0.3 * CV.KPH_TO_MS:
      if _masked_since is None:
        _masked_since = now
        _exit_intent = _right_blink_t is not None and now - _right_blink_t <= EXIT_INTENT_S + 1e-9
      if _exit_intent and now - _masked_since >= EXIT_CONFIRM_S - 1e-9:
        _baseline_ms = target_ms
        if _floor_held_ms is not None:
          anchored = min(_floor_held_ms, max(v_ego, target_ms))
          if anchored > _ceiling_ms:
            tl.update(anchored=True, anchorFrom=round(_ceiling_ms * KPH, 2),
                      anchorTo=round(anchored * KPH, 2))
            _ceiling_ms, _ceiling_rate = anchored, 0.0
        _masked_since = None
        _exit_intent = False
        tl['exitRelease'] = True
    else:
      _masked_since = None
      _exit_intent = False
    _baseline_ms = target_ms if _baseline_ms is None else max(_baseline_ms, target_ms)
    baseline_floor = min(_baseline_ms, v_ego)
  else:
    _baseline_ms = None
    _masked_since = None
    _exit_intent = False

  # The ramped ceiling — not the raw target — is what gets enforced. The floors
  # above still track the RAW target: they are statements about the limit
  # ("highest seen on this road", "driver's held speed"), not about the ramp.
  floors = [f for f in (baseline_floor, _gas_floor_ms) if f is not None]
  effective_floor = max(floors) if floors else None

  # Lead override (debounced). Qualifying = a non-safety confirmed limit and a
  # lead above the enforced target (enter x1.05, stay x1.00). A gas FLOOR still
  # held after release does not block it; a gas PRESS clears it (return above).
  # A safety-capped tick clears it with no
  # hold and no re-anchor (the cap was assigned directly above). The release
  # re-anchor runs HERE, before floored_target is computed, so a baseline floor
  # below v_ego can never be the output on the release tick.
  lead_state = None
  lead_out = v_cruise
  if safety_cap_kph is None:
    _clear_lead()   # fail closed: an older daemon cannot bound the override
  elif safety_capped:
    _clear_lead()
  else:
    margin = LEAD_STAY_MARGIN if _lead_on else LEAD_ENTER_MARGIN
    lead_kph = _lead_kph(sm)
    qualifying = lead_kph > 0.0 and lead_kph > target_ms * KPH * (1 + margin)
    if qualifying:
      cont = _lead_last_q_t is not None and _lead_last_q_t == prev_t
      _lead_q_s = _lead_q_s + (now - _lead_last_q_t) if cont else 0.0
      _lead_last_q_t = now
      if not _lead_on and _lead_q_s >= LEAD_OVERRIDE_ENTER_S - 1e-9:
        _lead_on = True
      if _lead_on:
        lead_state = 'lead_override'
    else:
      _lead_q_s = 0.0
      if _lead_on:
        if now - _lead_last_q_t >= LEAD_OVERRIDE_HOLD_S - 1e-9:
          anchored = min(_lead_held_ms, max(v_ego, target_ms))
          if anchored > _ceiling_ms:
            tl.update(anchored=True, anchorFrom=round(_ceiling_ms * KPH, 2),
                      anchorTo=round(anchored * KPH, 2))
            _ceiling_ms, _ceiling_rate = anchored, 0.0
          _clear_lead()
        else:
          lead_state = 'lead_hold'
      else:
        _lead_last_q_t = None

  # Override output: v_cruise bounded by the daemon's safetyCap (no offset,
  # immediate) but never below the held GAS floor (<= v_ego, so this never
  # accelerates): a masked cap below it must not step the output down under the
  # driver. NOT the baseline floor: min(baseline, v_ego) rises with the car, so
  # it would carry a lead's lift through a tightening curve cap. _lead_held_ms records min(v_ego, output) so the
  # release anchor can never be above what the override was outputting.
  if lead_state is not None:
    if safety_cap_ms > 0:
      lead_out = min(v_cruise, max(safety_cap_ms, _gas_floor_ms or 0.0))
    _lead_held_ms = min(v_ego, lead_out)
    if lead_out < v_cruise - 1e-9:
      tl['safetyBound'] = True   # the cap bounded the override output

  # Floor release re-anchor. The ceiling keeps descending while a floor holds
  # the output at the car's speed (it is a pure function of the limit), so the
  # moment the floor lets go the output would fall straight to a ceiling that
  # was never in effect — route 536: 68 -> 54 km/h in one update. Re-anchor the
  # ceiling at the car's speed instead, capped at what was actually being
  # output (never a higher cap than before) and never below the target; the
  # descent restarts from there at its normal rate. Safety caps are excluded:
  # they assign the target directly above and must keep acting at once.
  if _floor_held_ms is not None and not safety_capped \
      and (effective_floor is None or effective_floor <= _ceiling_ms):
    anchored = min(_floor_held_ms, max(v_ego, target_ms))
    if anchored > _ceiling_ms:
      tl.update(anchored=True,
                anchorFrom=tl['anchorFrom'] if tl['anchored'] else round(_ceiling_ms * KPH, 2),
                anchorTo=round(anchored * KPH, 2))
      _ceiling_ms, _ceiling_rate = anchored, 0.0

  # Safety-cap bound (2026-11-12 follow-up of the lead override). The daemon's
  # `safetyCap` (lowest safety-class candidate, published even when a guessed
  # limit is lower than it) binds the capped / not_binding path exactly as a cap
  # that is the visible minimum would: no offset, immediately. Without it a curve
  # cap ABOVE the guess was enforced by nothing while the ceiling descended or
  # the baseline floor held the car (route 537 seg 10: the cap tightened
  # 80/60/50/40 under the floor; the hook acted only when it reached the guess).
  #  1. Clamp the ceiling to the cap ONCE, after the release anchors above, so
  #     nothing lifts it back and the descent continues from the cap.
  #  2. Bound the output at max(cap, held GAS floor): only a held gas floor may
  #     stay above the cap (user decision 2026-11-12); the baseline floor may not.
  # No safetyCap (older daemon) or 0 -> no bound, identical to before.
  cap_ms = safety_cap_ms if safety_cap_ms > 0 else None
  if cap_ms is not None and _ceiling_ms > cap_ms:
    _ceiling_ms, _ceiling_rate = cap_ms, 0.0
    tl['safetyBound'] = True
  floored_target = _ceiling_ms if effective_floor is None else max(_ceiling_ms, effective_floor)
  if cap_ms is not None:
    bounded = min(floored_target, max(cap_ms, _gas_floor_ms or 0.0))
    if bounded < floored_target - 1e-9:
      tl['safetyBound'] = True
    floored_target = bounded
  # Record what was actually output: a floor release with the cap clearing on the
  # same tick then anchors at <= the previous output.
  _floor_held_ms = floored_target if effective_floor is not None and effective_floor > _ceiling_ms else None

  # Fast lead suggests a non-safety confirmed limit (guessed ones too) is wrong —
  # skip it, but never lift a safety cap: the daemon's safetyCap bounds the
  # output during override AND hold, with no offset and immediately (route 2fd:
  # a fast lead doesn't make a curve less tight). A cap ABOVE a guessed limit is
  # invisible to safetyCapped, which is why the field exists.
  if lead_state is not None:
    return _emit(lead_out, lead_state)

  # Enforce the cap directly; DCC comfort-limits the deceleration. floored_target
  # is <= v_ego whenever the limit dropped, so the cap never commands accel.
  if floored_target < v_cruise:
    return _emit(floored_target, 'capped')
  return _emit(v_cruise, 'not_binding')


def _pid_alive(name: str) -> bool:
  import os as _os
  try:
    pid = int(open(f'/data/plugins-runtime/.pids/{name}.pid').read().strip())
    _os.kill(pid, 0)
    return True
  except Exception:
    return False


# --- planner.curve_speed_enabled (openpilot 1.0) ----------------------------
# Upstream's CurveSpeed (-0.5 m/s2 in e2e at a_y >= 2.8 within 6 s) overlaps this
# plugin's curve caps. speedlimitd owns curve speed (layer contract), so while its
# Driving-panel toggle is ON the hook below switches CurveSpeed off; with the toggle
# OFF, or whenever speedlimitd cannot vouch for its own caps, upstream stays in charge.
CURVE_PARAM = 'CurveSpeedEnabled'
CURVE_CHECK_MAX_AGE_S = 1.0    # toggle + pid are re-read at most this often
CURVE_STATE_MAX_AGE_S = 3.0    # speedLimitState older than this: the daemon is not vouching (5 Hz)

_curve_check_t = None
_curve_toggle_on = True
_curve_alive = False


def _curve_owner_active(now) -> bool:
  """True only if speedlimitd is demonstrably enforcing its curve caps right now."""
  global _curve_check_t, _curve_toggle_on, _curve_alive
  if _curve_check_t is None or not (0.0 <= now - _curve_check_t < CURVE_CHECK_MAX_AGE_S):
    from config import read_plugin_param
    _curve_toggle_on = read_plugin_param('speedlimitd', CURVE_PARAM, '') != '0'
    _curve_alive = _pid_alive('speedlimitd')
    _curve_check_t = now
  if not (_curve_toggle_on and _curve_alive):
    return False
  d = _sl_data
  if not isinstance(d, dict) or _sl_data_t is None or not (0.0 <= now - _sl_data_t < CURVE_STATE_MAX_AGE_S):
    return False
  return d.get('curveCaps') is True   # an older daemon without the field never vouches


def on_curve_speed_enabled(enabled, sm):
  """planner.curve_speed_enabled: (enabled, sm) -> bool.

  Returns False (CurveSpeed off) only when the toggle is ON, the daemon is alive and its
  fresh speedLimitState says its curve caps are running. Everything else, including any
  exception, returns `enabled` untouched, and the planner honours only an explicit False,
  so a missing, disabled, dead, stale or raising speedlimitd leaves CurveSpeed active.
  """
  try:
    if enabled and _curve_owner_active(time.monotonic()):
      return False
  except Exception:
    pass
  return enabled


def on_health_check(acc, **kwargs):
  alive = _pid_alive("speedlimitd")
  result = {"status": "ok" if alive else "warning", "process_alive": alive}
  if not alive:
    result["warnings"] = ["speedlimitd process not running"]
  return {**acc, "speedlimitd": result}
