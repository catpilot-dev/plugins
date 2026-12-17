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
    self.helper = SimpleNamespace(CP=SimpleNamespace(pcmCruise=False), v_cruise_kph=60.0, v_cruise_cluster_kph=60.0)
    self.state(mode='speedlimitd', maxKph=88, maxSeq=0)

  def state(self, **kw):
    base = {'mode': 'speedlimitd', 'maxKph': 88, 'maxSeq': 0, 'maxLabel': 'OSM'}
    self._st = {**base, **kw}
    self.sub.push(**self._st)

  def tick(self, dt=0.01, enabled=True, prev=True, stock=None):
    """One card tick: pre hook, the stock step (stock(helper) or nothing), post hook."""
    self.t += dt
    self.ch.on_v_cruise_update(None, self.helper, None, enabled, prev)
    if stock:
      stock(self.helper)
    self.ch.on_v_cruise_updated(None, self.helper, None, enabled, prev)

  def press_plus(self, h):
    h.v_cruise_kph = h.v_cruise_cluster_kph = h.v_cruise_kph + 1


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
  assert env.helper.v_cruise_kph == 89          # the driver's press stands
  assert env.cmd.sent[0] == {'action': 'set_mode', 'mode': 'manual'}
  assert env.ch._latch is True
  # latched: next tick no seeding over the driver's value, no heartbeat
  n = len(env.alive.sent)
  env.tick(0.3)
  assert env.helper.v_cruise_kph == 89 and len(env.alive.sent) == n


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
  assert env.ch._latch is True and env.helper.v_cruise_kph == 89
  env.state(mode='manual', maxKph=0, maxSeq=1)            # ack
  env.tick(0.1)
  assert env.ch._latch is False
  n = len(env.cmd.sent)
  env.tick(1.0)
  assert len(env.cmd.sent) == n                           # no more resends after the ack
  assert env.helper.v_cruise_kph == 89                    # manual: no seeding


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
  assert env.helper.v_cruise_kph == 89                    # never re-seeded over the press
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
  assert env.ch._latch is False and env.helper.v_cruise_kph == 89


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


def test_switch_during_curve_starts_at_curve_max(env):
  env.state(mode='speedlimitd', maxKph=75, maxLabel='CURVE', maxSeq=0)
  env.tick()
  assert env.helper.v_cruise_kph == 75
  env.tick(stock=env.press_plus)
  assert env.helper.v_cruise_kph == 76                    # MAX 75 + one press, not the old 88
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
