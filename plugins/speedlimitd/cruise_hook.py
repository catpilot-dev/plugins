"""Card-process hooks: openpilot's set speed follows MAX in speedlimitd mode.

car.v_cruise_update (before the stock set-speed step) seeds the VCruiseHelper's
set speed with speedlimitd's published MAX, so any switch to manual starts at the
MAX the driver saw and a stalk press steps from it (MAX 88 + press = 89).
car.v_cruise_updated (after the stock step) notices a driver change of the set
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
  global _state, _state_t, _latch
  msg = _sub.drain('speedLimitState')
  if isinstance(msg, tuple) and len(msg) == 2 and isinstance(msg[1], dict):
    _state, _state_t = msg[1], now
  fresh = _state is not None and now - _state_t <= STATE_MAX_AGE_S
  if _latch and fresh:
    mode, seq = _state.get('mode'), _state.get('maxSeq', 0)
    if mode == 'manual' or (mode == 'speedlimitd' and seq > _latch_seq):
      _latch = False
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
  global _seeded, _hb_t
  _seeded = None
  try:
    if getattr(helper.CP, 'pcmCruise', False):
      return
    now = time.monotonic()
    _ensure_bus()
    fresh = _poll(now)
    if not fresh or _latch or _state.get('mode') != 'speedlimitd':
      return
    max_kph = _state.get('maxKph', 0)
    if not max_kph or max_kph <= 0:
      return
    seed = float(min(max(max_kph, V_CRUISE_MIN), V_CRUISE_MAX))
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
