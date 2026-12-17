"""Card-process hooks: openpilot's set speed follows MAX in speedlimitd mode.

car.v_cruise_update (before the stock set-speed step), while engaged in speedlimitd
mode, seeds the VCruiseHelper's set speed with speedlimitd's published MAX. Every
switch to manual starts at the CURRENT SPEED, rounded to the display unit (user
2026-12-17): a tap / RESUME (the daemon reports manual with a newer maxSeq) seeds vEgo
once; a stalk +/- press seeds vEgo before the stock step, so the result is vEgo +/- step.
car.v_cruise_updated (after the stock step) notices that driver change of the set
speed, latches, and asks speedlimitd to switch to manual.

Fail closed: whenever this hook cannot vouch for the set speed (state stale,
mode manual, latch set, any exception) it neither seeds nor publishes the
heartbeat on `speedlimit_seed_alive`; the planner raises above the driver's set
speed only while that heartbeat is fresh.

Plugin-bus topics (one publisher process per topic): this card process publishes
`speedlimit_mode_cmd_car` and `speedlimit_seed_alive` and nothing else.
All plugin-bus imports are lazy.

Spec: docs/superpowers/specs/2026-12-17-speedlimitd-max-block-design.md
Plan: docs/superpowers/plans/2026-12-17-speedlimitd-max-block.md (Task 3)
"""
import time

STATE_MAX_AGE_S = 1.0     # speedLimitState older than this behaves as if speedlimitd were off
HEARTBEAT_S = 0.2         # 5 Hz while seeding
RESEND_S = 0.5            # set_mode manual re-sent this often until acked
ACK_TIMEOUT_S = 3.0       # stop re-sending; the latch stays set
V_CRUISE_MIN, V_CRUISE_MAX = 8, 145   # stock set-speed range (selfdrive/car/cruise.py)

_sub = None
_pub_cmd = None
_pub_alive = None

_state = None             # last speedLimitState payload
_state_t = 0.0            # monotonic receipt time
_seeded = None            # value seeded this tick (None = not seeded)
_hb_t = -1e9
_latch = False            # driver changed the set speed; no seeding until the daemon says otherwise
_latch_t = 0.0
_latch_seq = 0
_last_cmd_t = -1e9
_logged = False
_seq_seen = None          # newest maxSeq observed (None until the first state)
_manual_seed_pending = False   # the daemon switched to manual (tap / RESUME): seed vEgo once
_metric = True
_metric_t = -1e9
CRUISE_LONG_PRESS = 50    # stock long-press interval (cruise.py)
KPH_PER_MPH = 1.609344
MANUAL_SEED_MIN_KPH = 30   # a manual start never below 30 km/h (a tap while crawling): 19 mph in imperial
MANUAL_SEED_MIN_MPH = 19


def _is_metric() -> bool:
  """Display unit, re-read every 2 s from the IsMetric param (km/h on any failure)."""
  global _metric, _metric_t
  now = time.monotonic()
  if now - _metric_t > 2.0:
    _metric_t = now
    try:
      from openpilot.common.params import Params
      _metric = bool(Params().get_bool("IsMetric"))
    except Exception:
      _metric = True
  return _metric


def _vego_set_speed(CS):
  """Current speed as a set speed in km/h: rounded to the display unit (km/h, or whole mph
  converted back), inside the stock range. None when CarState has no usable vEgo."""
  try:
    v = float(CS.vEgo)
  except (AttributeError, TypeError, ValueError):
    return None
  if _is_metric():
    kph = float(max(round(v * 3.6), MANUAL_SEED_MIN_KPH))
  else:
    kph = max(round(v * 2.2369363), MANUAL_SEED_MIN_MPH) * KPH_PER_MPH
  return float(min(max(kph, V_CRUISE_MIN), V_CRUISE_MAX))


def _step_tick(helper, CS) -> bool:
  """Will the stock logic step the set speed on this tick? A cruise button release, or a
  long-press interval (the same tests as VCruiseHelper._update_v_cruise_non_pcm)."""
  timers = getattr(helper, 'button_timers', None) or {}
  for b in getattr(CS, 'buttonEvents', None) or []:
    if not b.pressed and b.type.raw in timers:
      return True
  return any(t and t % CRUISE_LONG_PRESS == 0 for t in timers.values())


def _log_once(msg: str):
  global _logged
  if _logged:
    return
  _logged = True
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.exception(f"speedlimitd cruise_hook: {msg}")
  except Exception:
    pass


def _ensure_bus():
  global _sub, _pub_cmd, _pub_alive
  if _sub is None:
    from openpilot.selfdrive.plugins.plugin_bus import PluginSub
    _sub = PluginSub(['speedLimitState'])
  if _pub_cmd is None:
    from openpilot.selfdrive.plugins.plugin_bus import PluginPub
    _pub_cmd = PluginPub('speedlimit_mode_cmd_car')
  if _pub_alive is None:
    from openpilot.selfdrive.plugins.plugin_bus import PluginPub
    _pub_alive = PluginPub('speedlimit_seed_alive')


def _poll(now: float):
  """Take in the newest speedLimitState, release the latch when the daemon
  confirms manual or reports a later explicit switch, re-send the command."""
  global _state, _state_t, _latch, _seq_seen, _manual_seed_pending
  msg = _sub.drain('speedLimitState')
  new = isinstance(msg, tuple) and len(msg) == 2 and isinstance(msg[1], dict)
  if new:
    _state, _state_t = msg[1], now
  fresh = _state is not None and now - _state_t <= STATE_MAX_AGE_S
  acked_latch = False
  if _latch and fresh:
    mode, seq = _state.get('mode'), _state.get('maxSeq', 0)
    if mode == 'manual' or (mode == 'speedlimitd' and seq > _latch_seq):
      acked_latch = mode == 'manual'     # the stalk path already started the manual speed at vEgo +/- step
      _latch = False
  if new:
    mode, seq = _state.get('mode'), _state.get('maxSeq', 0)
    if _seq_seen is not None and seq > _seq_seen and mode == 'manual' and not acked_latch:
      _manual_seed_pending = True        # a tap / RESUME switched to manual: seed vEgo once
    elif mode != 'manual':
      _manual_seed_pending = False
    _seq_seen = seq                      # a lower seq is a daemon restart: re-baseline, no seed
  if _latch:
    _send_manual(now)
  return fresh


def _send_manual(now: float):
  global _last_cmd_t
  if now - _latch_t > ACK_TIMEOUT_S or now - _last_cmd_t < RESEND_S:
    return
  _pub_cmd.send({'action': 'set_mode', 'mode': 'manual'})
  _last_cmd_t = now


def on_v_cruise_update(default, helper, CS, enabled, prev_enabled):
  """Pre hook: seed the set speed with MAX."""
  global _seeded, _hb_t, _manual_seed_pending
  _seeded = None
  try:
    if getattr(helper.CP, 'pcmCruise', False):
      return
    now = time.monotonic()
    _ensure_bus()
    fresh = _poll(now)     # also while disengaged: a latched manual command is still re-sent / acked
    cruise = getattr(CS, 'cruiseState', None)
    if not enabled or (cruise is not None and not getattr(cruise, 'available', True)):
      # Not while disengaged / cruise unavailable (DSC off): a seeded set speed makes the stock
      # box show MAX as "set" (undimmed); the UI draws the dimmed MAX itself. Seeding resumes
      # with the engaged ticks. A pending tap seed is dropped (nothing engaged to start).
      _manual_seed_pending = False
      return
    if _manual_seed_pending:
      _manual_seed_pending = False
      v = _vego_set_speed(CS)
      if v is not None:
        helper.v_cruise_kph = helper.v_cruise_cluster_kph = v     # manual starts at the current speed, once
      return
    if not fresh or _latch or _state.get('mode') != 'speedlimitd':
      return
    max_kph = _state.get('maxKph', 0)
    if not max_kph or max_kph <= 0:
      return
    seed = float(min(max(max_kph, V_CRUISE_MIN), V_CRUISE_MAX))
    if enabled and prev_enabled and _step_tick(helper, CS):
      # a stalk press steps this tick: start it from the current speed (vEgo +/- step), the
      # post hook then sees the change and switches to manual
      seed = _vego_set_speed(CS) or seed
    helper.v_cruise_kph = helper.v_cruise_cluster_kph = seed
    _seeded = seed
    if now - _hb_t >= HEARTBEAT_S:
      _pub_alive.send({'t': now})
      _hb_t = now
  except Exception:
    _seeded = None
    _log_once("pre hook failed; not seeding")


def on_v_cruise_updated(default, helper, CS, enabled, prev_enabled):
  """Post hook: a driver change of the set speed switches to manual."""
  global _latch, _latch_t, _latch_seq, _last_cmd_t, _seeded, _hb_t
  seeded, _seeded = _seeded, None
  try:
    if seeded is None or not (enabled and prev_enabled) or helper.v_cruise_kph == seeded:
      return
    # Only a driver's button step counts: inside the stock range, with cruise available.
    # DSC off / cruise unavailable make stock set V_CRUISE_UNSET (255) or -1: not the driver.
    if not (V_CRUISE_MIN <= helper.v_cruise_kph <= V_CRUISE_MAX):
      return
    cruise = getattr(CS, 'cruiseState', None)
    if cruise is not None and not getattr(cruise, 'available', True):
      return
    now = time.monotonic()
    _latch = True
    _latch_t = now
    _latch_seq = (_state or {}).get('maxSeq', 0)
    _last_cmd_t = -1e9
    # revoke the heartbeat now: the planner must not raise over the driver's press
    _pub_alive.send({'t': 0.0, 'alive': False})
    _hb_t = now
    _send_manual(now)
  except Exception:
    _seeded = None
    _log_once("post hook failed")
