"""Slowing down for exits: the daemon's real publish code feeding the real planner_hook and cruise_hook.

Plan: docs/superpowers/plans/2026-12-23-exit-slowdown.md, changes 3 and 4.
"""
import importlib
import os
import sys
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_curve_max import KPH, Rig, rig  # noqa: E402, F401
from test_cruise_hook import FakePub, FakeSub  # noqa: E402

UNTOUCHED = ('speedLimit', 'roadLimit', 'roadLabel', 'safetyCap', 'curvatureCap', 'source', 'inferredSpeed')


class ExitRig(Rig):
  """Rig plus a road: the car drives along 外环高速, a ramp starts `ramp` m ahead; `takes_exit` puts it on the ramp."""

  def setup(self, ramp=250.0, v=80.0, takes_exit=True, country='cn', rhd=False, lanes=4):
    mw = self.mw
    self.pos, self.v, self.ramp, self.takes_exit, self.fix, self.map_calls = 0.0, v, ramp, takes_exit, True, 0
    mw._osm = NS(query=self._query, exit_context=self._context, tile_missing=False)
    mw._read_rhd_param = lambda: rhd
    mw._osm_default_resolved, mw._osm_tiles_written = True, True
    mw.country, mw.country_detected = country, True
    mw._mode_chosen = True   # speedlimitd mode, as if the driver had tapped it: abroad a drive starts in manual
    mw.lane_count_stable = lanes
    self.gps = NS(flags=1, latitude=31.3, longitude=121.6, bearingDeg=90.0)
    self.cs.gasPressed = False
    base = mw.sm.__getitem__.side_effect
    mw.sm.__getitem__ = MagicMock(side_effect=lambda k: self.gps if k == 'gpsLocationExternal' else base(k))
    mw.sm.updated = {'modelV2': False, 'carState': True, 'deviceState': True, 'gpsLocationExternal': True}
    self.log = []
    return self

  @property
  def on_ramp(self):
    return self.takes_exit and self.pos >= self.ramp

  def _query(self, lat, lon):
    ramp = self.on_ramp
    return {'wayRef': '', 'wayName': '', 'roadName': '' if ramp else '金海路', 'speedLimit': self.mw.last_osm_speed_kph / KPH, 'lanes': 0, 'roadContext': 1,
            'highwayType': 'trunk_link' if ramp else 'trunk', 'distance': 2.0, 'refDistances': {}}

  def _context(self, lat, lon, bearing):
    self.map_calls += 1
    ahead = self.ramp - self.pos
    return ([(ahead, 5.0)] if -40 <= ahead <= 400 else []), (('trunk_link', '', 2.0) if self.on_ramp else ('trunk', '金海路', 2.0))

  def go(self, seconds, **cs):
    """Closed loop: the car follows the output with at most 1.2 m/s2 down and 0.5 up."""
    for name, value in cs.items():
      setattr(self.cs, name, value)
    for _ in range(round(seconds / 0.05)):
      self.cs.vEgo = self.v / KPH
      self.gas = self.cs.gasPressed
      self.mw.sm.updated['gpsLocationExternal'] = self.fix
      out = self.step(self.v)
      self.log.append(NS(t=self.t, v=self.v, out=out, pos=self.pos, **{k: self.state[k] for k in ('maxKph', 'maxLabel', 'exitPhase', 'descent')}))
      self.v += min(max(out - self.v, -1.2 * KPH * 0.05), 0.5 * KPH * 0.05)
      self.pos += self.v / KPH * 0.05
    return self.state

  @property
  def max(self):
    return self.state['maxKph'], self.state['maxLabel']


@pytest.fixture
def road(rig):  # noqa: F811
  def make(limit=80, label='OSM', heartbeat=True, **kw):
    r = rig(limit=limit, label=label, heartbeat=heartbeat)
    r.__class__ = ExitRig
    return r.setup(**kw)
  return make


class TestExit:
  def test_60_on_the_main_road_and_the_ramp_without_a_step_or_a_slope_above_the_published_rate(self, road):
    r = road(v=88.0)
    r.go(1)
    assert r.max == (88, 'OSM') and (r.state['exitPhase'], r.state['exitWhy'], r.state['descent']) == (0, '', 0.5)
    r.go(0.2, rightBlinker=True)
    assert r.max == (60, 'EXIT') and (r.state['exitPhase'], r.state['exitWhy'], r.state['descent']) == (1, 'map', 0.5)
    assert r.state['safetyCapped'] is False
    r.go(1.8)
    r.go(0.2, rightBlinker=False)
    while r.pos < r.ramp:
      r.go(0.2)
    assert r.max == (60, 'EXIT')
    r.go(1.4)                                               # the next map query finds the car on the ramp
    assert r.max == (60, 'EXIT') and (r.state['exitPhase'], r.state['exitWhy'], r.state['descent']) == (2, 'ramp', 0.8)
    r.mw.lane_count_stable = 2
    r.go(0.2)
    assert r.max == (60, 'EXIT')
    r.go(16)
    assert r.v == pytest.approx(60, abs=0.5)
    start = next(i for i, x in enumerate(r.log) if x.exitPhase)
    assert r.log[start].out >= r.log[start].v - 0.1        # it begins at the car's speed
    for a, b in zip(r.log[start:], r.log[start + 1:]):
      assert a.out - b.out <= b.descent * KPH * 0.05 + 1e-6, 'output steeper than the published rate'
    assert min(b.out - a.out for a, b in zip(r.log[start:], r.log[start + 1:])) < -0.75 * KPH * 0.05       # 0.8 was used

  def test_nothing_else_published_changes(self, road):
    """The same drive with and without the signal: the road limit, the sign and the safety cap do not move."""
    seen = []
    for blinker in (False, True):
      r = road(v=80.0, limit=80)
      r.go(1)
      r.go(6, rightBlinker=blinker)
      assert (r.state['exitPhase'] > 0) is blinker
      seen.append({k: r.state[k] for k in UNTOUCHED})
    assert seen[0] == seen[1]

  def test_the_step_ends_at_once_when_the_exit_is_not_taken(self, road):
    r = road(takes_exit=False, ramp=100.0)
    r.go(0.2, rightBlinker=True)
    r.go(0.2, rightBlinker=False)
    assert r.max == (60, 'EXIT')
    while r.pos <= 161:
      r.go(0.2)
    r.go(0.4)
    assert r.max == (88, 'OSM') and r.state['exitWhy'] == 'passed'

  def test_a_limit_at_or_below_the_exit_max_stays_the_road_limit(self, road):
    r = road(limit=40, v=55.0)
    r.go(1, rightBlinker=True)
    assert r.max == (46, 'OSM') and r.state['exitPhase'] == 1

  def test_the_normal_limit_reaches_the_rule_not_the_exit_max(self, road):
    """The exit MAX itself is no road limit drop: the descent stays gentle until the road limit falls."""
    r = road(v=88.0, ramp=290.0)
    r.go(3, rightBlinker=True)
    assert r.state['descent'] == 0.5
    r.set_limit(40, 'OSM')
    r.go(0.2)
    assert r.max == (46, 'OSM') and r.state['descent'] == 0.8

  def test_hazard_lights(self, road):
    r = road()
    r.go(10, rightBlinker=True, leftBlinker=True)
    assert {x.maxKph for x in r.log} == {88} and {x.exitPhase for x in r.log} == {0}


class TestCameraStart:
  def test_fewer_published_lanes_after_a_signal(self, road):
    r = road(ramp=5000.0)
    r.go(1, rightBlinker=True)
    assert r.max == (88, 'OSM')
    r.mw.lane_count_stable = 2
    r.go(0.2)
    assert r.max == (60, 'EXIT') and r.state['laneCount'] == 2 and r.state['exitWhy'] == 'camera'
    r.mw.lane_count_stable = 3
    r.go(0.2)
    assert r.max == (88, 'OSM')

  def test_not_on_an_expressway(self, road):
    r = road(ramp=5000.0)
    query = r.mw._osm.query
    r.mw._osm.query = lambda *a: {**query(*a), 'highwayType': 'motorway'}
    r.go(1, rightBlinker=True)
    r.mw.lane_count_stable = 2
    r.go(1)
    assert r.state['osmHwType'] == 'motorway' and r.max == (88, 'OSM')


class TestCurve:
  def test_a_lower_curve_cap_wins_and_exit_comes_back(self, road):
    r = road(ramp=290.0)
    r.go(1, rightBlinker=True)
    r.mw.curvature_cap = 52
    r.go(0.2)
    assert r.max == (52, 'CURVE') and r.state['safetyCapped'] is True and r.log[-1].out == pytest.approx(52)
    r.mw.curvature_cap = 65
    r.go(0.2)
    assert r.max == (60, 'EXIT') and r.state['safetyCapped'] is False and r.state['safetyCap'] == 65
    assert r.log[-1].out <= 65

  def test_a_curve_cap_above_the_exit_max_still_binds_at_once(self, road):
    r = road(v=88.0, ramp=290.0)
    r.go(1)
    r.go(1, rightBlinker=True)
    assert r.max == (60, 'EXIT') and r.log[-1].out > 80     # still easing down
    r.mw.curvature_cap = 70
    r.go(0.2)
    assert r.max == (60, 'EXIT') and r.state['safetyCapped'] is False
    assert r.log[-1].out <= 70 + 1e-6


class TestDriver:
  def test_gas_ends_step_1(self, road):
    r = road()
    r.go(1, rightBlinker=True)
    r.go(0.2, gasPressed=True)
    assert r.max == (88, 'OSM') and r.state['exitWhy'] == 'gas'
    r.go(1, gasPressed=False)
    assert r.max == (88, 'OSM')

  def test_the_other_blinker_ends_it(self, road):
    r = road()
    r.go(1, rightBlinker=True)
    r.go(0.2, rightBlinker=False, leftBlinker=True)
    assert r.max == (88, 'OSM') and r.state['exitWhy'] == 'other side'

  def test_the_left_blinker_is_no_exit_signal_in_lhd(self, road):
    r = road()
    r.go(2, leftBlinker=True)
    assert r.max == (88, 'OSM')

  def test_the_exit_side_is_the_left_in_rhd(self, road):
    r = road(rhd=True)
    r.go(1, rightBlinker=True)
    assert r.max == (88, 'OSM')
    r.go(1, rightBlinker=False, leftBlinker=True)
    assert r.max == (60, 'EXIT')

  def test_a_switch_to_manual_resets_it(self, road):
    r = road(ramp=290.0)
    r.go(1, rightBlinker=True)
    r.go(0.2, rightBlinker=False)
    r.mw.confirmed = False
    r.go(0.2)
    assert r.max == (0, 'MANUAL') and (r.state['exitPhase'], r.state['exitWhy'], r.state['descent']) == (0, '', 0.5)
    r.mw.confirmed = True
    r.go(1)
    assert r.max == (88, 'OSM')

  def test_the_seeded_set_speed_follows_exit(self, road, monkeypatch):
    import plugins.speedlimitd.cruise_hook as ch
    importlib.reload(ch)
    ch._sub, ch._pub_cmd, ch._pub_alive, ch._is_metric = FakeSub(), FakePub(), FakePub(), lambda: True
    r = road()
    monkeypatch.setattr(ch, 'time', NS(monotonic=lambda: r.t))
    helper = NS(CP=NS(pcmCruise=False), v_cruise_kph=88.0, v_cruise_cluster_kph=88.0, button_timers={})
    seeds = []
    for blinker in (False, True):
      r.go(0.4, rightBlinker=blinker)
      ch._sub.msgs.append(('speedLimitState', r.state))
      cs = NS(vEgo=22.0, cruiseState=NS(available=True), buttonEvents=[])
      ch.on_v_cruise_update(None, helper, cs, True, True)
      ch.on_v_cruise_updated(None, helper, cs, True, True)
      seeds.append(helper.v_cruise_kph)
    assert seeds == [88.0, 60.0] and ch._pub_cmd.sent == []         # and it is not taken for a driver's press

  def test_a_faster_lead_does_not_lift_exit(self, road):
    r = road(limit=80, label='VISION', v=95.0)
    r.lead_kph = 100.0
    r.go(3)
    assert r.telem[-1]['state'] == 'lead_override'
    r.go(0.2, rightBlinker=True)
    assert r.max == (60, 'EXIT') and r.telem[-1]['state'] != 'lead_override'
    outs = [x.out for x in r.log[-5:]]
    assert max(a - b for a, b in zip(outs[1:], outs[2:])) <= 0.5 * KPH * 0.05 + 1e-6
    r.go(14)
    assert r.telem[-1]['vCruiseOut'] < 90


class TestFailures:
  def on_the_ramp_at_0_8(self, road, **kw):
    r = road(v=88.0, ramp=55.0, limit=100, **kw)
    r.go(1)
    r.go(4, rightBlinker=True)
    assert r.state['exitPhase'] == 2 and r.state['descent'] == 0.8 and r.log[-1].out > 65
    return r

  def steepest(self, r, outs):
    return max(a - b for a, b in zip(outs, outs[1:])) / (KPH * 0.05)

  def test_state_going_stale_descends_at_0_5(self, road):
    r = self.on_the_ramp_at_0_8(road)
    outs = [r.log[-1].out]
    r.ph._sl_data_t = r.t                                   # the daemon died; the set speed stays at 46
    for _ in range(300):
      r.t += 0.05
      r.ph._sl_data, r.ph._alive_data, r.ph._alive_t = r.state, {'t': r.t}, r.t
      outs.append(r.ph.on_v_cruise(46 / KPH, outs[-1] / KPH, {'carState': NS(gasPressed=False), 'radarState': NS(leadOne=NS(present=False, vLead=0.0))}) * KPH)
      if r.telem[-1]['state'] == 'stale':
        break
    k = len(outs)
    for _ in range(500):
      r.t += 0.05
      outs.append(r.ph.on_v_cruise(46 / KPH, outs[-1] / KPH, {'carState': NS(gasPressed=False), 'radarState': NS(leadOne=NS(present=False, vLead=0.0))}) * KPH)
    assert r.telem[-1]['state'] == 'stale' and k == 22
    assert self.steepest(r, outs[k - 2:]) <= 0.5 + 1e-6 and outs[-1] == pytest.approx(46, abs=0.1)

  def test_heartbeat_loss_descends_at_0_5(self, road):
    r = self.on_the_ramp_at_0_8(road)
    r.heartbeat = False
    n = len(r.log)
    r.go(5)
    assert self.steepest(r, [x.out for x in r.log[n - 1:]]) <= 0.5 + 1e-6

  def test_an_older_daemon_without_descent(self, road):
    r = self.on_the_ramp_at_0_8(road)
    del r.state['descent']
    outs = [r.hook(r.v)]
    for _ in range(60):
      r.t += 0.05
      outs.append(r.hook(r.v))
    assert self.steepest(r, outs[13:]) <= 0.5 + 1e-6

  @pytest.mark.parametrize('country', ['', 'de', 'au'])
  def test_other_countries_and_an_unknown_one(self, road, country):
    r = road(country=country, limit=80)
    r.go(2, rightBlinker=True)
    r.mw.lane_count_stable = 2
    r.go(2)
    assert {x.maxKph for x in r.log} == {88} and {x.exitPhase for x in r.log} == {0} and r.map_calls == 0
    r.set_limit(40, 'OSM')
    assert r.go(0.4)['descent'] == 0.5

  @pytest.mark.parametrize('context', [lambda *a: ([], None), lambda *a: 1 / 0, lambda *a: None])
  def test_no_map(self, road, context):
    r = road()
    r.mw._osm.exit_context = context
    r.go(3, rightBlinker=True)
    assert {x.maxKph for x in r.log} == {88}

  def test_an_old_fix_starts_nothing(self, road):
    r = road()
    r.go(1)
    r.fix = False
    r.go(1.6)
    calls = r.map_calls
    r.go(0.4)
    r.go(1, rightBlinker=True)
    assert r.max == (88, 'OSM') and r.map_calls == calls
    r.fix = True
    r.go(1.2)
    assert r.max == (60, 'EXIT')

  def test_an_old_fix_does_not_count_as_new_map_queries(self, road):
    """One main-road match followed by a GPS loss is still one match."""
    r = self.on_the_ramp_at_0_8(road)
    r.takes_exit, r.mw.lane_count_stable = False, 2
    calls = r.map_calls
    while r.map_calls == calls:
      r.go(0.2)
    r.fix = False
    r.go(5)
    assert r.state['exitPhase'] == 2 and r.map_calls == calls + 1

  def test_an_old_ramp_match_does_not_start_step_2(self, road):
    """Matched on the ramp 60 m too early, then no fix: driving on to the ramp start proves nothing."""
    r = road(ramp=200.0, v=60.0)
    r.go(1, rightBlinker=True)
    context = r.mw._osm.exit_context
    r.mw._osm.exit_context = lambda *a: (context(*a)[0], ('trunk_link', '', 2.0))
    r.go(1.2)
    r.fix = False
    while r.pos < 200:
      r.go(0.2)
    assert r.state['exitPhase'] == 1

  @pytest.mark.parametrize('far', [15.1, 40.0])
  def test_a_ramp_more_than_15_m_away_is_not_under_the_car(self, road, far):
    r = road(ramp=30.0)
    context = r.mw._osm.exit_context
    r.mw._osm.exit_context = lambda *a: (context(*a)[0], ('trunk_link', '', far))
    r.go(2, rightBlinker=True)
    assert r.state['exitPhase'] == 1

  def test_nan_speed(self, road):
    r = road(ramp=100.0, takes_exit=False)
    r.mw.sm.updated['carState'] = True
    r.cs.rightBlinker = True
    r.cs.vEgo = float('nan')
    for _ in range(5):
      p = r.publish()
      r.t += 0.2
    assert p['exitPhase'] == 0
    r.cs.vEgo = 80 / KPH
    assert r.publish()['exitPhase'] == 1
    r.cs.vEgo, r.cs.rightBlinker = float('nan'), False
    for _ in range(60):                                     # the distance goes on at the last good speed: it ends
      r.t += 0.2
      p = r.publish()
    assert p['exitPhase'] == 0 and p['exitWhy'] == 'passed' and p['maxKph'] == 88

  def test_dead_car_state_resets_it(self, road):
    """The blinker of the last message must not signal for ever."""
    r = road(ramp=290.0)
    r.go(1, rightBlinker=True)
    r.mw.sm.updated['carState'] = False
    r.go(0.8)
    assert r.state['exitPhase'] == 1
    r.go(0.6)
    assert r.max == (88, 'OSM')

  def test_a_clock_jump_resets_it(self, road):
    r = road(ramp=290.0)
    r.go(1, rightBlinker=True)
    r.go(0.2, rightBlinker=False)
    assert r.state['exitPhase'] == 1
    r.t += 60.0
    r.k = 0
    r.go(0.2)
    assert r.max == (88, 'OSM')

  def test_an_error_in_the_rule_leaves_the_normal_max(self, road, monkeypatch):
    r = road()
    monkeypatch.setattr(r.mw._exit, 'update', lambda *a: 1 / 0)
    p = r.go(1, rightBlinker=True)
    assert r.max == (88, 'OSM') and (p['exitPhase'], p['exitWhy'], p['descent']) == (0, 'error', 0.5)

  def test_an_unresolved_session_shows_no_max(self, road):
    r = road()
    r.mw.sm.updated['deviceState'] = False
    r.go(1, rightBlinker=True)
    assert r.max == (0, 'MANUAL')
