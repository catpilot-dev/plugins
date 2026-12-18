"""Tests for cruise_hook — the card-process hooks that keep openpilot's set speed at MAX in speedlimitd mode.

Spec: docs/superpowers/specs/2026-12-17-speedlimitd-max-block-design.md, plan Task 3.
"""
import os
import sys
import importlib
from types import SimpleNamespace

import pytest

_PLUGINS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
if _PLUGINS_DIR not in sys.path:
  sys.path.insert(0, _PLUGINS_DIR)
_REPO_ROOT = os.path.dirname(_PLUGINS_DIR)
if _REPO_ROOT not in sys.path:
  sys.path.insert(0, _REPO_ROOT)


class FakeSub:
  def __init__(self):
    self.msgs = []
    self.raise_on_drain = False

  def push(self, **kw):
    self.msgs.append(('speedLimitState', kw))

  def drain(self, topic=None):
    if self.raise_on_drain:
      raise RuntimeError('bus down')
    last = None
    while self.msgs:
      last = self.msgs.pop(0)
    return last


class FakePub:
  def __init__(self):
    self.sent = []

  def send(self, data):
    self.sent.append(dict(data))


class Env:
  def __init__(self, ch, monkeypatch):
    self.ch = ch
    self.t = 100.0
    self.sub, self.cmd, self.alive = FakeSub(), FakePub(), FakePub()
    ch._sub, ch._pub_cmd, ch._pub_alive = self.sub, self.cmd, self.alive
    monkeypatch.setattr(ch.time, 'monotonic', lambda: self.t)
    self.helper = SimpleNamespace(CP=SimpleNamespace(pcmCruise=False), v_cruise_kph=60.0, v_cruise_cluster_kph=60.0,
                                  button_timers={'acc': 0, 'dec': 0})
    self.v_ego = 25.0                       # m/s = 90 km/h
    ch._is_metric = lambda: True
    self.state(mode='speedlimitd', maxKph=88, maxSeq=0)

  def state(self, **kw):
    base = {'mode': 'speedlimitd', 'maxKph': 88, 'maxSeq': 0, 'maxLabel': 'OSM'}
    self._st = {**base, **kw}
    self.sub.push(**self._st)

  def tick(self, dt=0.01, enabled=True, prev=True, stock=None, available=True):
    """One card tick: pre hook, the stock step (stock(helper) or nothing), post hook.
    stock=env.press_plus is a stalk press: its release event is in CarState.buttonEvents, as on the car."""
    self.t += dt
    ev = [SimpleNamespace(type=SimpleNamespace(raw='acc'), pressed=False)] if getattr(stock, 'is_press', False) else []
    CS = SimpleNamespace(vEgo=self.v_ego, cruiseState=SimpleNamespace(available=available), buttonEvents=ev)
    self.ch.on_v_cruise_update(None, self.helper, CS, enabled, prev)
    if stock:
      stock(self.helper)
    self.ch.on_v_cruise_updated(None, self.helper, CS, enabled, prev)

  def press_plus(self, h):
    h.v_cruise_kph = h.v_cruise_cluster_kph = h.v_cruise_kph + 1

  press_plus.is_press = True


@pytest.fixture
def env(monkeypatch):
  import plugins.speedlimitd.cruise_hook as ch
  importlib.reload(ch)
  return Env(ch, monkeypatch)


def test_seeds_max_in_speedlimitd_mode(env):
  env.tick()
  assert env.helper.v_cruise_kph == 88 and env.helper.v_cruise_cluster_kph == 88
  assert env.cmd.sent == []
  assert len(env.alive.sent) == 1 and env.alive.sent[0]['t'] == pytest.approx(env.t)


def test_heartbeat_5hz(env):
  for _ in range(100):      # 1 s at 100 Hz
    env.tick(0.01)
  assert 4 <= len(env.alive.sent) <= 6


def test_stalk_change_switches_to_manual(env):
  env.tick()
  env.tick(stock=env.press_plus)
  assert env.helper.v_cruise_kph == 91          # vEgo (90) seeded before the stock step, then the press: vEgo + 1
  assert env.cmd.sent[0] == {'action': 'set_mode', 'mode': 'manual'}
  assert env.ch._latch is True
  # latched: next tick no seeding over the driver's value, no heartbeat
  n = len(env.alive.sent)
  env.tick(0.3)
  assert env.helper.v_cruise_kph == 91 and len(env.alive.sent) == n


def test_latch_revokes_the_heartbeat(env):
  env.tick()
  env.tick(stock=env.press_plus)
  last = env.alive.sent[-1]
  assert last.get('alive') is False and last['t'] == 0.0     # a planner reading t sees it stale at once


def test_engage_press_does_not_switch(env):
  # engagement tick: stock initialize_v_cruise rewrites the set speed; not a driver change
  env.tick(prev=False, stock=lambda h: setattr(h, 'v_cruise_kph', 100.0))
  assert env.cmd.sent == [] and env.ch._latch is False
  env.tick()
  assert env.helper.v_cruise_kph == 88          # seeded again from the next tick


def test_disengaged_set_speed_change_does_not_switch(env):
  env.tick(enabled=False, prev=False, stock=lambda h: setattr(h, 'v_cruise_kph', 255))
  assert env.cmd.sent == [] and env.ch._latch is False


def test_latch_until_ack(env):
  env.tick()
  env.tick(stock=env.press_plus)
  env.state(mode='speedlimitd', maxKph=88, maxSeq=0)      # daemon has not acted yet
  env.tick(0.1)
  assert env.ch._latch is True and env.helper.v_cruise_kph == 91
  env.state(mode='manual', maxKph=0, maxSeq=1)            # ack
  env.tick(0.1)
  assert env.ch._latch is False
  n = len(env.cmd.sent)
  env.tick(1.0)
  assert len(env.cmd.sent) == n                           # no more resends after the ack
  assert env.helper.v_cruise_kph == 91                    # manual: no seeding


def test_resend_until_ack(env):
  env.tick()
  env.tick(stock=env.press_plus)
  for _ in range(6):
    env.state(mode='speedlimitd', maxKph=88, maxSeq=0)    # fresh state, no ack
    env.tick(0.25)
  assert 3 <= len(env.cmd.sent) <= 5                      # ~every 0.5 s
  assert all(c == {'action': 'set_mode', 'mode': 'manual'} for c in env.cmd.sent)


def test_latch_timeout_stays_lower_only(env):
  env.tick()
  env.tick(stock=env.press_plus)
  for _ in range(20):                                     # 5 s, daemon never acks
    env.state(mode='speedlimitd', maxKph=88, maxSeq=0)
    env.tick(0.25)
  assert env.ch._latch is True
  assert env.helper.v_cruise_kph == 91                    # never re-seeded over the press
  n = len(env.alive.sent)
  env.tick(0.2)
  assert len(env.alive.sent) == n                         # no heartbeat while latched
  # a later explicit switch back (newer maxSeq) releases the latch
  env.state(mode='speedlimitd', maxKph=88, maxSeq=2)
  env.tick(0.2)
  assert env.ch._latch is False
  env.tick(0.2)
  assert env.helper.v_cruise_kph == 88


def test_manual_report_releases_latch_without_seeding(env):
  env.tick()
  env.tick(stock=env.press_plus)
  env.state(mode='manual', maxKph=0, maxSeq=1)
  env.tick(0.1)
  assert env.ch._latch is False and env.helper.v_cruise_kph == 91


def test_manual_mode_no_seed(env):
  env.state(mode='manual', maxKph=0, maxSeq=1)
  env.tick()
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == []


def test_stale_state_no_seed(env):
  env.tick()
  n = len(env.alive.sent)
  env.helper.v_cruise_kph = 70.0
  env.tick(1.5)                                           # no new state for > 1 s
  assert env.helper.v_cruise_kph == 70 and len(env.alive.sent) == n


def test_no_state_ever_no_seed(env):
  env.sub.msgs.clear()
  env.tick()
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == []


def test_zero_max_no_seed(env):
  env.state(maxKph=0)
  env.tick()
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == []


def test_pcm_car_noop(env):
  env.helper.CP.pcmCruise = True
  env.tick()
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == [] and env.cmd.sent == []


def test_stalk_during_a_curve_starts_at_vego(env):
  env.state(mode='speedlimitd', maxKph=75, maxLabel='CURVE', maxSeq=0)
  env.tick()
  assert env.helper.v_cruise_kph == 75
  env.tick(stock=env.press_plus)
  assert env.helper.v_cruise_kph == 91                    # vEgo (90) + one press: the curve MAX is not the start
  assert env.cmd.sent[0]['mode'] == 'manual'


def test_exception_no_seed_no_heartbeat(env):
  env.sub.raise_on_drain = True
  env.tick()
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == [] and env.cmd.sent == []
  env.tick(0.2)                                           # logged once, still safe
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == []


def test_seed_is_clamped_to_the_stock_range(env):
  env.state(maxKph=160)
  env.tick()
  assert env.helper.v_cruise_kph == 145
  env.tick(stock=lambda h: None)
  assert env.cmd.sent == []


# --- gate 2 (2026-12-17) -------------------------------------------------------------------

@pytest.mark.parametrize('value', [255, 300.0, 0.0, -1.0, 7.0, 146.0])
def test_non_driver_set_speed_change_does_not_latch(env, value):
  """DSC off / cruise unavailable: stock sets the set speed to V_CRUISE_UNSET (255). Not the driver."""
  env.tick()
  env.tick(stock=lambda h: setattr(h, 'v_cruise_kph', value))
  assert env.ch._latch is False and env.cmd.sent == []


def test_cruise_unavailable_does_not_latch(env):
  env.tick(available=True)
  env.tick(stock=lambda h: setattr(h, 'v_cruise_kph', 89.0), available=False)   # in range, but cruise unavailable
  assert env.ch._latch is False and env.cmd.sent == []


def test_a_press_with_cruise_available_still_latches(env):
  env.tick(available=True)
  env.tick(stock=env.press_plus, available=True)
  assert env.ch._latch is True and env.cmd.sent[0]['mode'] == 'manual'


def test_no_seed_while_disengaged(env):
  """Seeding while disengaged would make the stock box show MAX as "set" instead of '-'
  (the UI draws nothing while disengaged). No seed, no heartbeat."""
  env.tick(enabled=False, prev=False)
  env.tick(enabled=False, prev=True)
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == []


def test_seeding_resumes_the_tick_after_engagement(env):
  env.tick(enabled=False, prev=False)
  env.tick(enabled=True, prev=False)          # engagement tick (stock initialises the speed)
  env.tick(enabled=True, prev=True)
  assert env.helper.v_cruise_kph == 88


def test_no_seed_while_cruise_is_unavailable(env):
  env.tick(available=False)
  assert env.helper.v_cruise_kph == 60 and env.alive.sent == []


def test_latch_command_is_still_resent_while_disengaged(env):
  env.tick()
  env.tick(stock=env.press_plus)
  n = len(env.cmd.sent)
  env.state(mode='speedlimitd', maxKph=88, maxSeq=0)
  env.tick(0.6, enabled=False, prev=False)       # driver disengaged inside the 3 s ack window
  assert len(env.cmd.sent) == n + 1


# --- user change 2026-12-17: every switch to manual starts at the current speed ---------------

def test_tap_to_manual_seeds_vego_once(env):
  env.tick()
  assert env.helper.v_cruise_kph == 88
  env.state(mode='manual', maxKph=0, maxSeq=1)               # tap / RESUME: the daemon reports manual, newer seq
  env.tick(0.1)
  assert env.helper.v_cruise_kph == 90 and env.helper.v_cruise_cluster_kph == 90   # round(25 m/s * 3.6)
  assert env.cmd.sent == []                                  # a tap needs no command from the card hook
  env.helper.v_cruise_kph = env.helper.v_cruise_cluster_kph = 95.0   # the driver's own steps from here
  env.tick(0.1)
  env.tick(0.1)
  assert env.helper.v_cruise_kph == 95


def test_tap_seed_rounds_to_the_display_unit(env):
  env.ch._is_metric = lambda: False
  env.v_ego = 25.0                                           # 55.9 mph -> 56 mph
  env.tick()
  env.state(mode='manual', maxKph=0, maxSeq=1)
  env.tick(0.1)
  assert env.helper.v_cruise_kph == pytest.approx(56 * 1.609344)


@pytest.mark.parametrize('v_ego,expect', [(1.0, 8.0), (50.0, 145.0), (24.9, 90.0)])
def test_tap_seed_is_clamped_to_the_stock_range(env, v_ego, expect):
  env.tick()
  env.v_ego = v_ego
  env.state(mode='manual', maxKph=0, maxSeq=1)
  env.tick(0.1)
  assert env.helper.v_cruise_kph == expect


def test_the_ack_of_a_stalk_switch_does_not_reseed(env):
  env.tick()
  env.tick(stock=env.press_plus)                              # vEgo 90 + 1
  assert env.helper.v_cruise_kph == 91
  env.state(mode='manual', maxKph=0, maxSeq=1)                # the daemon acks
  env.tick(0.1)
  env.tick(0.1)
  assert env.helper.v_cruise_kph == 91 and env.ch._latch is False


def test_first_observation_in_manual_does_not_seed(env):
  """A card-process restart (or a daemon restarted into manual): nothing to switch from."""
  env.sub.msgs.clear()
  env.state(mode='manual', maxKph=0, maxSeq=3)
  env.tick()
  assert env.helper.v_cruise_kph == 60


def test_tap_while_disengaged_does_not_seed(env):
  env.tick()
  env.state(mode='manual', maxKph=0, maxSeq=1)
  env.tick(0.1, enabled=False, prev=False)
  assert env.helper.v_cruise_kph == 88                        # untouched; no stale seed later
  env.tick(0.1)
  assert env.helper.v_cruise_kph == 88


def test_every_switch_to_manual_seeds(env):
  env.tick()
  env.state(mode='manual', maxKph=0, maxSeq=1)
  env.tick(0.1)
  assert env.helper.v_cruise_kph == 90
  env.state(mode='speedlimitd', maxKph=88, maxSeq=2)
  env.tick(0.1)
  assert env.helper.v_cruise_kph == 88                        # MAX seeding resumes
  env.v_ego = 20.0
  env.state(mode='manual', maxKph=0, maxSeq=3)
  env.tick(0.1)
  assert env.helper.v_cruise_kph == 72


def test_long_press_tick_seeds_vego_too(env):
  env.tick()
  env.helper.button_timers['acc'] = 50                        # stock steps by 5 on the long-press tick
  def stock(h):
    h.v_cruise_kph = h.v_cruise_cluster_kph = h.v_cruise_kph + 5
  env.tick(stock=stock)
  assert env.helper.v_cruise_kph == 95 and env.ch._latch is True and env.cmd.sent[0]['mode'] == 'manual'


def test_a_press_the_stock_ignores_does_not_switch(env):
  """A release event the stock logic does not act on (standstill, pressed before engaging): the set
  speed is left at the seed for that one tick, no latch; MAX seeding is back on the next tick."""
  def ignored(h):
    pass
  ignored.is_press = True
  env.tick()
  env.tick(stock=ignored)
  assert env.helper.v_cruise_kph == 90                        # the seed of that tick
  env.tick()
  assert env.ch._latch is False and env.cmd.sent == [] and env.helper.v_cruise_kph == 88


def test_lka_tick_seeds_and_does_not_latch_manual(env):
  """BMW LKA mode: openpilot steers (enabled), DCC off (cruiseState not enabled), no cruise buttons: the set
  speed is still seeded (the stock box must not show a stale value) and nothing latches to manual."""
  def lka_tick(dt=0.01):
    env.t += dt
    CS = SimpleNamespace(vEgo=env.v_ego, cruiseState=SimpleNamespace(available=True, enabled=False), buttonEvents=[])
    env.ch.on_v_cruise_update(None, env.helper, CS, True, True)
    env.ch.on_v_cruise_updated(None, env.helper, CS, True, True)
  lka_tick()
  assert env.helper.v_cruise_kph == 88 and env.helper.v_cruise_cluster_kph == 88      # seeded with MAX
  lka_tick(0.3)
  assert env.ch._latch is False and env.cmd.sent == []
  assert len(env.alive.sent) >= 1
