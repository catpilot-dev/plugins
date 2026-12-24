"""MAX 60 on ramps: the daemon's real publish code feeding the real planner_hook.

Plan: docs/superpowers/plans/2026-12-24-ramp-max-60.md.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_curve_max import KPH, rig  # noqa: E402, F401
from test_exit_daemon import UNTOUCHED, road  # noqa: E402, F401

LINK = ('trunk_link', '', 2.0)
TRUNK = ('trunk', '金海路', 2.0)


@pytest.fixture
def link(road):  # noqa: F811
  """A two-lane road with a guessed limit of 40; `r.way` is what the map matches under the car."""
  def make(way=LINK, limit=40, label='VISION', v=46.0, **kw):
    r = road(limit=limit, label=label, v=v, **{'lanes': 2, 'takes_exit': False, 'ramp': 5000.0, **kw})
    r.way = way
    r.mw._osm.exit_context = lambda *a: ([], r.way)
    return r
  return make


def seen(r, since=0):
  return {(x.maxKph, x.maxLabel) for x in r.log[since:]}


def no_step_and_no_slope_above_the_published_rate(log):
  for a, b in zip(log, log[1:]):
    assert a.out - b.out <= b.descent * KPH * 0.05 + 1e-6, 'output steeper than the published rate'


class TestFloor:
  def test_60_with_the_second_map_query(self, link):
    r = link()
    r.go(1)
    assert r.max == (46, 'VISION') and r.state['rampMax'] is False
    r.go(1.2)
    assert r.max == (60, 'VISION') and r.state['rampMax'] is True and r.state['safetyCapped'] is False
    r.go(10)
    assert r.v == pytest.approx(60, abs=0.5)

  def test_a_motorway_link_too(self, link):
    r = link(way=('motorway_link', '', 2.0))
    r.go(3)
    assert r.max == (60, 'VISION')

  @pytest.mark.parametrize('limit,label,expected', [(30, 'VISION', 35), (40, 'OSM', 46), (60, 'VISION', 69)])
  def test_other_limits_are_not_raised(self, link, limit, label, expected):
    r = link(limit=limit, label=label)
    r.go(5)
    assert seen(r) == {(expected, label)} and r.state['rampMax'] is False

  @pytest.mark.parametrize('way', [('primary_link', '', 2.0), ('secondary_link', '', 2.0), ('primary', 'a', 2.0),
                                   TRUNK, ('trunk_link', '', 15.1), None])
  def test_off_a_ramp(self, link, way):
    r = link(way=way)
    r.go(5)
    assert seen(r) == {(46, 'VISION')} and r.state['rampMax'] is False

  def test_one_false_match_does_nothing(self, link):
    r = link(way=TRUNK)
    r.go(1.2)
    calls = []

    def context(*a):
      calls.append(r.way)
      r.way = TRUNK                                         # only this query sees the link
      return [], calls[-1]
    r.way, r.mw._osm.exit_context = LINK, context
    r.go(4)
    assert calls.count(LINK) == 1 and seen(r) == {(46, 'VISION')}

  def test_a_yolo_sign_value_wins(self, link):
    r = link()
    r.mw.yolo_speed, r.mw.yolo_last_seen = 40, r.t
    r.go(5)
    assert r.state['yoloSpeed'] == 40 and seen(r) == {(46, 'VISION')} and r.state['rampMax'] is False

  @pytest.mark.parametrize('country', ['', 'de', 'au'])
  def test_other_countries_and_an_unknown_one(self, link, country):
    r = link(country=country)
    r.go(5)
    assert seen(r) == {(46, 'VISION')} and r.state['rampMax'] is False

  @pytest.mark.parametrize('cap,expected', [(59, (59, 'CURVE')), (60, (60, 'VISION'))])
  def test_the_curve_cap(self, link, cap, expected):
    r = link()
    r.go(3)
    r.mw.curvature_cap = cap
    r.go(0.2)
    assert r.max == expected and r.state['rampMax'] is True
    assert r.state['safetyCapped'] is (cap < 60) and r.state['safetyCap'] == cap

  def test_a_lead_below_63_is_not_followed_above_60(self, link):
    r = link(v=60.0)
    r.go(3)
    r.lead_kph = 62.0
    r.go(2)
    assert r.telem[-1]['state'] != 'lead_override'
    r.lead_kph = 70.0
    r.go(2)
    assert r.telem[-1]['state'] == 'lead_override'

  def test_nothing_else_published_changes(self, link):
    states = []
    for way in (TRUNK, LINK):
      r = link(way=way)
      r.go(5)
      assert r.state['rampMax'] is (way == LINK)
      states.append({k: r.state[k] for k in UNTOUCHED + ('descent', 'exitPhase', 'exitWhy')})
    assert states[0] == states[1]


class TestResets:
  def test_manual_mode(self, link):
    r = link()
    r.go(3)
    r.mw.confirmed = False
    r.go(0.2)
    assert r.max == (0, 'MANUAL') and r.state['rampMax'] is False
    r.mw.confirmed = True
    r.go(0.2)
    assert r.max == (46, 'VISION'), 'it starts over'
    r.go(2)
    assert r.max == (60, 'VISION')

  def test_no_recent_car_state(self, link):
    r = link()
    r.go(3)
    r.mw.sm.updated['carState'] = False
    r.go(1.4)
    assert r.max == (46, 'VISION') and r.state['rampMax'] is False

  def test_a_clock_jump(self, link):
    r = link()
    r.go(3)
    assert r.max == (60, 'VISION')
    r.t += 60.0
    r.k = 0
    r.go(0.2)
    assert r.max == (46, 'VISION')

  @pytest.mark.parametrize('broken', ['_exit', '_ramp'])
  def test_an_error_in_either_rule(self, link, monkeypatch, broken):
    r = link()
    r.go(3)
    with monkeypatch.context() as m:
      m.setattr(getattr(r.mw, broken), 'update', lambda *a: 1 / 0)
      r.go(0.4)
      assert r.max == (46, 'VISION') and r.state['rampMax'] is False and r.state['exitWhy'] == 'error'
    r.go(0.2)
    assert r.max == (46, 'VISION'), 'it starts over'

  def test_an_unresolved_session(self, link):
    r = link()
    r.mw.sm.updated['deviceState'] = False
    r.go(2.6)
    assert r.max == (0, 'MANUAL') and r.state['rampMax'] is False


class TestEnd:
  def test_back_10_s_after_the_ramp_without_a_step(self, link):
    r = link(v=60.0)
    r.go(8)
    r.way = TRUNK
    n = len(r.log)
    r.go(9.0)
    assert seen(r, n) == {(60, 'VISION')}
    r.go(2.0)
    assert r.max == (46, 'VISION') and r.state['rampMax'] is False and r.state['descent'] == 0.5
    r.go(12)
    assert r.v == pytest.approx(46, abs=0.5)
    no_step_and_no_slope_above_the_published_rate(r.log[n:])

  @pytest.mark.parametrize('highway', ['primary', 'tertiary'])
  def test_a_slower_road_ends_it_on_that_query(self, link, highway):
    r = link(v=60.0)
    r.go(8)
    assert r.max == (60, 'VISION')
    r.way = (highway, 'a', 2.0)
    n = len(r.log)
    r.go(1.2)
    assert r.max == (46, 'VISION')
    r.go(12)
    assert r.v == pytest.approx(46, abs=0.5)
    no_step_and_no_slope_above_the_published_rate(r.log[n:])

  def test_a_gap_in_the_match_does_not_flicker(self, link):
    r = link()
    r.go(3)
    n = len(r.log)
    for way in (None, LINK, None, TRUNK, LINK):
      r.way = way
      r.go(4)
    assert seen(r, n) == {(60, 'VISION')}

  def test_no_gps_ends_it_after_10_s(self, link):
    r = link()
    r.go(3)
    r.fix = False
    n = len(r.log)
    r.go(9.0)
    assert seen(r, n) == {(60, 'VISION')}
    r.go(4.0)                                               # 2 s the context stays fresh, then 10 s
    assert r.max == (46, 'VISION')

  def test_merge_onto_a_trunk_road_without_a_dip(self, link):
    r = link(v=60.0)
    r.go(3)
    n = len(r.log)
    r.way = TRUNK
    r.go(5)
    r.set_limit(60, 'VISION')
    r.go(10)
    assert r.max == (69, 'VISION') and r.state['rampMax'] is False
    assert min(x.maxKph for x in r.log[n:]) == 60


class TestWithTheExitRule:
  def step_2(self, road, lanes=2, limit=40, label='VISION', v=55.0):  # noqa: F811
    r = road(limit=limit, label=label, v=v, lanes=lanes, ramp=60.0)
    r.go(1)
    r.go(0.2, rightBlinker=True)
    r.go(0.2, rightBlinker=False)
    while r.state['exitPhase'] != 2:
      assert r.pos < 120
      r.go(0.2)
    return r

  def test_one_match_is_enough(self, road):  # noqa: F811
    r = self.step_2(road)
    assert r.max == (60, 'VISION') and r.state['rampMax'] is True

  def test_a_gps_loss_changes_nothing_during_step_2(self, road):  # noqa: F811
    r = self.step_2(road)
    r.fix = False
    n = len(r.log)
    while r.state['exitPhase'] == 2:
      r.go(0.2)
    assert seen(r, n) == {(60, 'VISION')} and r.log[-1].t - r.log[n].t > 15
    n = len(r.log)
    r.go(9.0)                                               # the 10 s run from the end of step 2
    assert seen(r, n) == {(60, 'VISION')}
    r.go(2.0)
    assert r.max == (46, 'VISION')

  @pytest.mark.parametrize('highway', ['primary', 'tertiary'])
  def test_a_slower_road_ends_the_floor_also_in_step_2(self, road, highway):  # noqa: F811
    r = self.step_2(road)
    context = r.mw._osm.exit_context
    r.mw._osm.exit_context = lambda *a: (context(*a)[0], (highway, 'a', 2.0))
    r.go(1.2)
    assert r.state['exitPhase'] == 2 and r.max == (46, 'VISION') and r.state['rampMax'] is False

  def test_after_a_signalled_limit_drop_the_descent_is_never_above_0_8(self, road):  # noqa: F811
    r = self.step_2(road, limit=80, v=80.0)
    r.set_limit(40, 'VISION')
    r.go(4)
    assert r.max == (60, 'VISION') and r.state['rampMax'] is True and r.state['descent'] == 0.8
    n = len(r.log)
    r.mw._osm.exit_context = lambda *a: ([], ('primary', 'a', 2.0))
    r.go(14)
    assert r.max == (46, 'VISION')
    no_step_and_no_slope_above_the_published_rate(r.log[n:])

  @pytest.mark.parametrize('lanes', [1, 2, 4])
  def test_exit_60_on_the_main_road_and_on_the_ramp(self, road, lanes):  # noqa: F811
    r = road(limit=80, label='OSM', v=80.0, lanes=lanes, ramp=60.0)
    r.go(1)
    r.go(0.2, rightBlinker=True)
    assert r.max == (60, 'EXIT') and r.state['exitPhase'] == 1
    r.go(0.2, rightBlinker=False)
    while r.state['exitPhase'] != 2:
      r.go(0.2)
    assert r.max == (60, 'EXIT') and r.state['rampMax'] is False
    r.set_limit(30 if lanes == 1 else 40, 'VISION')
    r.go(4)
    if lanes == 1:
      assert r.max == (35, 'VISION') and r.state['rampMax'] is False
    else:
      assert r.max == (60, 'VISION') and r.state['rampMax'] is True
