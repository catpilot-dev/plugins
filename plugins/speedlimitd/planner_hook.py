import math
import time

from openpilot.common.constants import CV

# The offset tiers live in max_rule (shared with the daemon's MAX). The plugin
# dir is on sys.path on the device; the package form is the dev/test layout.
try:
  from max_rule import offset_percent as _effective_offset_percent
except ImportError:
  from plugins.speedlimitd.max_rule import offset_percent as _effective_offset_percent

# Lead vehicle override (VISION limits only). A lead above a guessed (VISION) limit
# suggests the guess is wrong, so the car may follow it above MAX — never faster than
# the lead: the override target is the followed lead's LAST speed (decision C,
# 2026-12-17), held through the override hold, after which the ceiling descends to MAX
# at CEIL_A_DOWN. OSM, EXIT and MANUAL MAX are hard limits (no override); a CURVE MAX is a
# safety cap (no override). While ON the output is also bounded by the daemon's
# `safetyCap` (the lowest safety-class candidate, published even when a guessed limit
# is lower than it), so a fast lead never lifts a curve cap (route 2fd).
# Half of the measured qualifying episodes are one-to-five-tick spikes, so the override
# is debounced: ON after LEAD_OVERRIDE_ENTER_S of continuous qualifying ticks, OFF after
# LEAD_OVERRIDE_HOLD_S without one. Release re-anchors the ceiling once at the car's
# speed (no step below v_ego). A safety-capped tick or a gas press clears it at once.
# The trigger is relative to the ENFORCED target (MAX), with hysteresis (2026-11-12
# replay, route 538): enter above MAX x (1 + LEAD_ENTER_MARGIN); once ON a tick keeps
# it alive above MAX x (1 + LEAD_STAY_MARGIN).
LEAD_ENTER_MARGIN = 0.05
LEAD_STAY_MARGIN = 0.0
LEAD_OVERRIDE_ENTER_S = 0.5  # s of continuous qualifying ticks before it turns ON
LEAD_OVERRIDE_HOLD_S = 1.0   # s since the last qualifying tick before it turns OFF

# --- Jerk-limited allowed-speed ceiling ---
# The enforced target does not jump between limits; it slides under a
# trapezoidal acceleration profile so both its value and its slope are
# continuous. Setpoint GAP is what drives DCC deceleration on this car
# (corr +0.746), so a step change in the target is a brake spike — three of
# them for an 80 -> 40 drop under the old fixed-time ladder.
# Only the DESCENT is shaped. A rising limit is a release, not a manoeuvre:
# the ceiling goes straight to the higher target and DCC's own ~+0.5 m/s²
# envelope shapes the acceleration from there.
CEIL_A_DOWN = 0.5    # m/s²  peak descent rate, and the fallback for the published one
CEIL_A_DOWN_MAX = 0.8  # m/s²  highest `descent` accepted from the daemon (exits): speedlimitd's
                     #       COMFORT_BRAKE, so the ramp is never steeper than a safety cap
CEIL_J_DOWN = 0.5    # m/s³  jerk limit on the descent
CEIL_DT_MAX = 0.2    # s     dt clamp (plannerd ticks at DT_MDL = 0.05)

# --- MAX block (spec 2026-12-17-speedlimitd-max-block-design) ---
# The daemon publishes the MAX (maxKph / maxLabel / mode). In speedlimitd mode the
# planner targets it, and may RAISE the output above the driver's set speed only
# while the card-process hook vouches that it keeps the set speed at MAX: a fresh
# heartbeat on `speedlimit_seed_alive`. Otherwise the hook is lower-only (today's
# behaviour, capped at MAX). Manual mode is a passthrough except a CURVE cap.
STATE_MAX_AGE_S = 1.0       # speedLimitState older than this behaves as if speedlimitd were off
HEARTBEAT_MAX_AGE_S = 1.0   # speedlimit_seed_alive older than this: no raise
MANUAL_SEED_GRACE_S = 0.3   # after a switch to manual, how long an unchanged set speed counts as 'seed not yet arrived'
RAISE_MAX_KPH = 145.0       # a raise never goes above the stock set-speed range (V_CRUISE_MAX)

_sl_sub = None
_sl_data = None
_sl_data_t = None   # monotonic time the latest speedLimitState arrived
_alive_sub = None
_alive_data = None  # last speedlimit_seed_alive payload {'t': card monotonic, ['alive': False]}
_alive_t = None     # monotonic time (this process) it arrived

# Ceiling state.
_ceiling_ms = None    # jerk-limited allowed-speed ceiling (m/s); None = uninitialised
_ceiling_rate = 0.0   # its current slope (m/s², signed)
_last_t = None        # monotonic timestamp of the last ceiling advance
_prev_target_ms = None  # previous tick's raw target, to detect a fresh drop
_prev_mode = None     # mode of the last valid tick ('speedlimitd' / 'manual')
_sld_vin_ms = None    # the set speed the last speedlimitd tick saw (the seeded MAX)
_man_grace_until = 0.0   # a switch to manual: until then an unchanged set speed means the vEgo seed has not arrived
_was_manual = False   # last valid tick was manual mode: the next speedlimitd tick anchors at v_ego
_after_gas = False    # a gas press ended: re-anchor the ceiling at v_ego on the next tick

# Output guard: continuity of OUR raised output (see _guard_output).
_gd_ms = None         # guarded output while it descends (None = guard idle)
_gd_rate = 0.0
_prev_out_ms = None   # previous tick's output
_prev_vin_ms = None   # previous tick's incoming set speed
_out_slope = 0.0      # previous tick's output slope (m/s2)
_gd_last_t = None

# Lead-override state.
_lead_q_s = 0.0          # continuous qualifying time (s)
_lead_on = False         # override active (entered the debounce, not yet released)
_lead_last_q_t = None    # monotonic time of the last qualifying tick
_lead_held_ms = None     # v_ego on the last tick the override was ON
_lead_speed_ms = 0.0     # the followed lead's speed on the last qualifying tick (decision C)

# Enforcement telemetry. The daemon publishes what the LIMIT is; without this
# the enforcement side — ceiling, anchor, whether the cap even bound — is
# invisible in the rlog. bus_logger auto-discovers topics from /tmp/plugin_bus/,
# so this needs no registration; entries land in pluginBusLog.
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


def _drain(topic, sub):
  """(sub, msg): (re)connect to `topic` when its socket is (re)created, drain the newest message."""
  import os
  path = f'/tmp/plugin_bus/{topic}'
  # Recreate sub if socket was recycled (the publisher's restart deletes + rebinds)
  if sub is not None and not os.path.exists(path):
    try:
      sub.close()
    except Exception:
      pass
    sub = None
  if sub is None and os.path.exists(path):
    try:
      from openpilot.selfdrive.plugins.plugin_bus import PluginSub
      sub = PluginSub([topic])
    except Exception:
      return None, None
  if sub is None:
    return None, None
  try:
    msg = sub.drain(topic)
    if msg is not None and isinstance(msg, tuple) and len(msg) == 2:
      return sub, msg[1]
  except Exception:
    pass
  return sub, None


def _get_sl_data():
  """Update _sl_data from plugin bus if available."""
  global _sl_sub, _sl_data, _sl_data_t
  _sl_sub, data = _drain('speedLimitState', _sl_sub)
  if data is not None:
    _sl_data = data
    _sl_data_t = time.monotonic()


def _get_alive_data():
  """Update the card hook's heartbeat from the plugin bus if available."""
  global _alive_sub, _alive_data, _alive_t
  _alive_sub, data = _drain('speedlimit_seed_alive', _alive_sub)
  if data is not None:
    _alive_data = data
    _alive_t = time.monotonic()


def _heartbeat_fresh(now) -> bool:
  """True while the card hook has vouched within HEARTBEAT_MAX_AGE_S. A revoking
  message (alive False or t <= 0) counts as none. Both the receipt time and the
  card's own `t` (CLOCK_MONOTONIC is system-wide on Linux, so the two processes
  share it) must be fresh."""
  d = _alive_data
  if not isinstance(d, dict) or _alive_t is None or d.get('alive') is False:
    return False
  t = d.get('t')
  if not isinstance(t, (int, float)) or t <= 0.0:
    return False
  return now - _alive_t <= HEARTBEAT_MAX_AGE_S and now - t <= HEARTBEAT_MAX_AGE_S


def _descent_rate(state) -> float:
  """The daemon's `descent` (m/s2) within CEIL_A_DOWN..CEIL_A_DOWN_MAX; CEIL_A_DOWN if missing or not a finite number."""
  d = state.get('descent')
  if isinstance(d, bool) or not isinstance(d, (int, float)) or not math.isfinite(d):
    return CEIL_A_DOWN
  return min(max(d, CEIL_A_DOWN), CEIL_A_DOWN_MAX)


def _advance_ceiling(ceiling_ms, rate_ms2, target_ms, dt, a_down=CEIL_A_DOWN):
  """Advance the allowed-speed ceiling one tick toward target_ms, at a_down at most.

  Returns (ceiling_ms, rate_ms2). A pure function of its arguments and the
  CEIL_* constants — no vehicle state, no clock — so the trajectory for a
  given limit change is always the same.

  A RISING target is applied at once. Only the descent is shaped, under a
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
  want = -min(a_down, reach)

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
  global _lead_q_s, _lead_on, _lead_last_q_t, _lead_held_ms, _lead_speed_ms
  _lead_q_s = 0.0
  _lead_on = False
  _lead_last_q_t = None
  _lead_held_ms = None
  _lead_speed_ms = 0.0


def _gas_pressed(sm) -> bool:
  try:
    return bool(sm['carState'].gasPressed)
  except Exception:
    return False


def _guard_output(out, v_cruise, v_ego, now, hard, enabled=True, a_down=CEIL_A_DOWN):
  """Continuity of the raised output. While the planner raises above the set speed (a MAX
  above it, a lead override), ANY transition that lowers the output — tap / RESUME / stalk
  latch to manual, stale state, heartbeat loss, a lead release — must descend, not step.
  So when the previous output was above the previous set speed (ours, not the driver's) and
  this tick would drop it by more than the descent rate allows, the output is held and comes
  down on the jerk-limited ceiling profile (a_down / CEIL_J_DOWN) from its last slope.
  The held value never exceeds what the car is doing: it is anchored at
  min(previous output, max(v_ego, new target)) and clamped to max(v_ego, target) on every
  tick. A cap far above the car would let it accelerate after the driver asked it to hold or
  slow (gate 2 re-check); if v_ego is at or below the new target there is no guard at all.
  Anchoring at v_ego is itself a step of the CAP, but not of the setpoint gap (the car is
  already at v_ego), which is the same argument as the fresh-drop anchor above.
  `hard` (curve / safety cap, or None) is never held above: those stay immediate. A driver's
  own set-speed step is not ours and is not guarded."""
  global _gd_ms, _gd_rate, _prev_out_ms, _prev_vin_ms, _out_slope, _gd_last_t
  dt = min(max(now - _gd_last_t, 0.0), CEIL_DT_MAX) if _gd_last_t is not None else 0.0
  _gd_last_t = now
  final = out
  ramp = max(a_down, -_ceiling_rate)       # a ceiling still easing off a firmer rate is no step
  if enabled:
    if _gd_ms is None and _prev_out_ms is not None and _prev_vin_ms is not None \
        and _prev_out_ms > _prev_vin_ms + 1e-6 and out < _prev_out_ms - ramp * dt - 1e-6:
      _gd_ms, _gd_rate = min(_prev_out_ms, max(v_ego, out)), min(0.0, max(-a_down, _out_slope))
    if _gd_ms is not None:
      g, r = _advance_ceiling(_gd_ms, _gd_rate, out, dt, a_down)
      if g > max(v_ego, out) + 1e-9:
        g, r = max(v_ego, out), 0.0          # never above what the car is doing
      if hard is not None and g > hard:
        g, r = hard, 0.0
      if g <= out + 1e-9:
        _gd_ms, _gd_rate = None, 0.0
      else:
        _gd_ms, _gd_rate, final = g, r, g
  else:
    _gd_ms, _gd_rate = None, 0.0
  _out_slope = (final - _prev_out_ms) / dt if (_prev_out_ms is not None and dt > 0) else 0.0
  _prev_out_ms, _prev_vin_ms = final, v_cruise
  return final


def _reset_all():
  """Clear the ceiling and the lead override. Clearing the ceiling means the
  next valid limit is applied immediately rather than ramped from a stale value."""
  global _ceiling_ms, _ceiling_rate, _last_t, _prev_target_ms, _after_gas
  _clear_lead()
  _ceiling_ms = None
  _ceiling_rate = 0.0
  _last_t = None
  _prev_target_ms = None
  _after_gas = False


def on_v_cruise(v_cruise, v_ego, sm):
  global _ceiling_ms, _ceiling_rate, _last_t, _prev_target_ms, _was_manual, _after_gas
  global _prev_mode, _sld_vin_ms, _man_grace_until
  global _lead_q_s, _lead_on, _lead_last_q_t, _lead_held_ms, _lead_speed_ms

  KPH = CV.MS_TO_KPH
  tl = {'state': 'no_data', 'vEgo': round(v_ego * KPH, 1),
        'vCruiseIn': round(v_cruise * KPH, 1), 'vCruiseOut': round(v_cruise * KPH, 1),
        'limit': 0, 'target': 0.0, 'ceiling': 0.0, 'ceilingRate': 0.0,
        'source': None, 'safetyCapped': False, 'anchored': False,
        'anchorFrom': 0.0, 'anchorTo': 0.0, 'capActive': False,
        'leadKph': round(_lead_kph(sm), 1), 'safetyCap': 0, 'safetyBound': False,
        'maxKph': 0, 'maxLabel': '', 'mode': '', 'raiseAllowed': False}

  hard = [None]    # a curve / safety cap bounding this tick's output: never held above by the guard
  a_down = CEIL_A_DOWN   # this tick's descent rate; only a fresh, vouched-for state changes it

  def _emit(out, state, guard=True):
    out = _guard_output(out, v_cruise, v_ego, time.monotonic(), hard[0], enabled=guard, a_down=a_down)
    tl['state'] = state
    tl['vCruiseOut'] = round(out * KPH, 1)
    tl['capActive'] = out < v_cruise - 1e-9
    if _ceiling_ms is not None:
      tl['ceiling'] = round(_ceiling_ms * KPH, 2)
      tl['ceilingRate'] = round(_ceiling_rate, 3)
    _publish(tl)
    return out

  _get_sl_data()      # update from plugin bus
  _get_alive_data()
  now = time.monotonic()
  if _sl_data is None:
    _reset_all()
    return _emit(v_cruise, 'no_data')
  # One max-age in every consumer: stale state behaves as if speedlimitd were off.
  if _sl_data_t is None or not (0.0 <= now - _sl_data_t <= STATE_MAX_AGE_S):
    _reset_all()
    return _emit(v_cruise, 'stale')

  mode = _sl_data.get('mode')
  max_kph = _sl_data.get('maxKph')
  max_label = _sl_data.get('maxLabel')
  if mode not in ('speedlimitd', 'manual') or not isinstance(max_kph, (int, float)):
    _reset_all()                # an older daemon without the MAX fields
    return _emit(v_cruise, 'no_data')
  tl.update(mode=mode, maxKph=int(max_kph), maxLabel=max_label or '',
            limit=_sl_data.get('speedLimit', 0), source=_sl_data.get('source'))

  # --- manual mode: passthrough, except a CURVE cap (no offset, direct) ---------
  # A switch to manual starts at the current speed (the card hook seeds the set speed with vEgo,
  # or vEgo +/- step on a stalk press): the target is where the car is, so there is no step and no
  # acceleration, and no ease-down guard. If that seed reaches the planner a tick late (the set
  # speed still equals the speedlimitd one), the output is v_ego for that tick, not the old target.
  if mode == 'manual':
    _reset_all()
    _was_manual = True
    if _prev_mode == 'speedlimitd':
      _man_grace_until = now + MANUAL_SEED_GRACE_S
    _prev_mode = 'manual'
    base = v_cruise
    if now < _man_grace_until and _sld_vin_ms is not None and abs(v_cruise - _sld_vin_ms) < 1e-6:
      base = v_ego
    else:
      _man_grace_until = 0.0
    if _gas_pressed(sm):
      return _emit(v_cruise, 'gas', guard=False)
    if max_label == 'CURVE' and max_kph > 0:
      out = min(base, max_kph * CV.KPH_TO_MS)
      return _emit(out, 'capped' if out < base - 1e-9 else 'manual', guard=False)
    return _emit(base, 'manual', guard=False)

  _prev_mode = 'speedlimitd'
  _sld_vin_ms = v_cruise
  if max_kph <= 0:
    _reset_all()
    return _emit(v_cruise, 'no_limit')

  # --- speedlimitd mode ----------------------------------------------------------
  safety_capped = _sl_data.get('safetyCapped', True)
  target_ms = max_kph * CV.KPH_TO_MS
  raise_allowed = _heartbeat_fresh(now)
  if raise_allowed:
    a_down = _descent_rate(_sl_data)
  # safetyCap (km/h) from the daemon; None = an older daemon without the field,
  # in which case the override fails closed (nothing qualifies).
  safety_cap_kph = _sl_data.get('safetyCap')
  safety_cap_ms = (safety_cap_kph or 0) / 3.6
  tl.update(safetyCap=int(safety_cap_kph or 0), safetyCapped=bool(safety_capped),
            target=round(target_ms * KPH, 2), raiseAllowed=raise_allowed)
  # A curve cap (CURVE label or a safety-capped tick) is assigned directly: a
  # tightening curve cannot wait out a 24 s ramp.
  direct = max_label == 'CURVE' or bool(safety_capped)
  if direct:
    hard[0] = target_ms
  gas = _gas_pressed(sm)

  # Advance the jerk-limited ceiling toward the target. This runs before the
  # gas early-return on purpose: the ceiling is a pure function of the limit,
  # so a gas press must not freeze it.
  prev_t = _last_t
  if _ceiling_ms is None or direct:
    _ceiling_ms, _ceiling_rate = target_ms, 0.0
    if not direct and _was_manual and v_ego > target_ms:
      # manual -> speedlimitd while above MAX: anchor at the car's speed and
      # descend, instead of a one-step drop (the set speed is re-seeded at MAX).
      tl.update(anchored=True, anchorFrom=round(target_ms * KPH, 2), anchorTo=round(v_ego * KPH, 2))
      _ceiling_ms, _ceiling_rate = v_ego, 0.0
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
    _ceiling_ms, _ceiling_rate = _advance_ceiling(_ceiling_ms, _ceiling_rate, target_ms, dt, a_down)
    if _after_gas and not gas and v_ego > _ceiling_ms:
      # Gas released above MAX: no hold floor — anchor at v_ego and descend to MAX
      # at the descent rate, instead of dropping the output to MAX in one step.
      tl.update(anchored=True, anchorFrom=round(_ceiling_ms * KPH, 2), anchorTo=round(v_ego * KPH, 2))
      _ceiling_ms, _ceiling_rate = v_ego, 0.0
  _was_manual = False
  _last_t = now
  _prev_target_ms = target_ms

  # Gas pedal: universal suspend (all sources, incl. safety caps). No hold floor:
  # the release anchors the ceiling at v_ego (above) and it descends to MAX.
  if gas:
    _after_gas = True
    _clear_lead()
    return _emit(v_cruise, 'gas', guard=False)
  _after_gas = False

  # Lead override (debounced, VISION only). Qualifying = a VISION MAX that is not
  # a safety cap and a lead above MAX (enter x1.05, stay x1.00). OSM / EXIT / MANUAL /
  # CURVE: MAX is a hard limit. A safety-capped tick clears it with no hold and no
  # re-anchor (the cap was assigned directly above). The release re-anchor runs
  # here so the output can never fall below v_ego on the release tick.
  lead_state = None
  lead_out = None
  if safety_cap_kph is None or direct or max_label != 'VISION':
    _clear_lead()   # fail closed: an older daemon cannot bound the override
  else:
    margin = LEAD_STAY_MARGIN if _lead_on else LEAD_ENTER_MARGIN
    lead_kph = _lead_kph(sm)
    qualifying = lead_kph > 0.0 and lead_kph > target_ms * KPH * (1 + margin)
    if qualifying:
      cont = _lead_last_q_t is not None and _lead_last_q_t == prev_t
      _lead_q_s = _lead_q_s + (now - _lead_last_q_t) if cont else 0.0
      _lead_last_q_t = now
      _lead_speed_ms = lead_kph * CV.KPH_TO_MS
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

  # Safety-cap bound (2026-11-12 follow-up of the lead override). The daemon's
  # `safetyCap` (lowest safety-class candidate, published even when a guessed
  # limit is lower than it) binds the ceiling and the output exactly as a cap
  # that is the visible minimum would: no offset, immediately.
  cap_ms = safety_cap_ms if safety_cap_ms > 0 else None
  if cap_ms is not None and _ceiling_ms > cap_ms:
    _ceiling_ms, _ceiling_rate = cap_ms, 0.0
    tl['safetyBound'] = True
  if cap_ms is not None:
    hard[0] = cap_ms if hard[0] is None else min(hard[0], cap_ms)

  # Override output (decision C): follow the lead, never faster than it — the
  # lead's LAST speed (held through the hold) — and never below the ceiling; bounded
  # by safetyCap. Lower-only (no heartbeat) it is also bounded by the set speed.
  raise_cap_ms = max(v_cruise, RAISE_MAX_KPH * CV.KPH_TO_MS)   # only binds above the stock range
  if lead_state is not None:
    lead_out = min(max(_lead_speed_ms, _ceiling_ms), raise_cap_ms)
    if cap_ms is not None and lead_out > cap_ms:
      lead_out = cap_ms
      tl['safetyBound'] = True
    if not raise_allowed:
      lead_out = min(lead_out, v_cruise)
    # _lead_held_ms records min(v_ego, output) so the release anchor can never be
    # above what the override was outputting.
    _lead_held_ms = min(v_ego, lead_out)
    return _emit(lead_out, lead_state)

  out = min(_ceiling_ms, raise_cap_ms) if raise_allowed else min(v_cruise, _ceiling_ms)
  if cap_ms is not None and out > cap_ms:
    out = cap_ms
    tl['safetyBound'] = True
  if out < v_cruise - 1e-9:
    return _emit(out, 'capped')
  if raise_allowed and out > v_cruise + 1e-9:
    return _emit(out, 'raised')
  return _emit(out, 'not_binding')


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


def on_health_check(acc, sm=None, **kwargs):
  alive = _pid_alive("speedlimitd")
  # only_onroad process: dead is a fault only once deviceState says onroad
  fault = not alive and sm is not None and sm.seen['deviceState'] and sm['deviceState'].started
  result = {"status": "warning" if fault else "ok", "process_alive": alive}
  if fault:
    result["warnings"] = ["speedlimitd process not running"]
  return {**acc, "speedlimitd": result}
