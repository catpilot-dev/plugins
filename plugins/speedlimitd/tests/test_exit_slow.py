"""ExitSlow, the exit rule: every transition and limit of the plan at its boundary.

Plan: docs/superpowers/plans/2026-12-23-exit-slowdown.md, change 2.
"""
import math
import os
import random
import sys

import pytest

_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
if _REPO_ROOT not in sys.path:
  sys.path.insert(0, _REPO_ROOT)

from plugins.speedlimitd.exit_slow import ExitSlow, MAX_GAP_S, OnRamp  # noqa: E402

DT = 0.2
OFF, GENTLE, FIRM = 0, 0.5, 0.8
MAIN = ('trunk', '金海路', 3.0)
RAMP = ('trunk_link', '', 2.0)
ANOTHER = ('primary', 'another road', 2.0)


class Drive:
  """A car on the main road with a ramp starting `ramp` m ahead; one map query per second."""

  def __init__(self, v=80.0, ramp=200.0, side=5.0, lanes=4, limit=80, way=MAIN, name_after=None):
    self.x = ExitSlow()
    self.t, self.pos, self.k = 1000.0, 0.0, 0
    self.v, self.ramp, self.side, self.lanes, self.limit, self.way = v, ramp, side, lanes, limit, way
    self.on_ramp = self.exit = self.other = self.gas = self.expressway = False
    self.out = (OFF, GENTLE)

  def tick(self, dt=DT, **kw):
    for name, value in kw.items():
      assert hasattr(self, name)
      setattr(self, name, value)
    ramps = [] if self.ramp is None or not -40 <= self.ramp - self.pos <= 400 else [(self.ramp - self.pos, self.side)]
    way = RAMP if self.on_ramp else self.way
    self.out = self.x.update(self.t, self.v, self.exit, self.other, ramps, self.on_ramp, way, self.k // 5,
                             self.lanes, self.pos, self.limit, self.gas, self.expressway)
    self.t += dt
    self.pos += self.v / 3.6 * dt if math.isfinite(self.v) else 0.0
    self.k += 1
    return self.out

  def run(self, seconds, **kw):
    return [self.tick(**(kw if i == 0 else {})) for i in range(round(seconds / DT))]

  def to_ramp_start(self, before=0.0):
    while self.pos < self.ramp - before:
      self.tick()

  @property
  def max(self):
    return self.out[0]


def on_the_ramp(**kw):
  """Signalled, past the ramp start by a few metres and matched on the ramp: step 2."""
  d = Drive(**kw)
  d.tick(exit=True)
  d.to_ramp_start()
  d.tick(on_ramp=True, exit=False)
  assert d.x.phase == 2
  return d


class TestStep1ByMap:
  def test_a_signal_before_a_ramp_starts_it(self):
    d = Drive()
    assert d.tick() == (OFF, GENTLE) and d.x.phase == 0 and d.x.why == ''
    assert d.tick(exit=True) == (60, GENTLE) and d.x.phase == 1 and d.x.why == 'map'

  @pytest.mark.parametrize('kw,starts', [
    (dict(ramp=300.0), True), (dict(ramp=300.1), False), (dict(ramp=-24.9), True), (dict(ramp=-25.0), False),
    (dict(side=10.0), True), (dict(side=10.1), False), (dict(side=-10.0), True), (dict(side=-10.1), False),
    (dict(v=50.0), True), (dict(v=49.9), False), (dict(v=float('nan')), False), (dict(ramp=None), False)])
  def test_limits(self, kw, starts):
    assert (Drive(**kw).tick(exit=True)[0] == 60) is starts

  @pytest.mark.parametrize('kw', [dict(gas=True), dict(on_ramp=True), dict(exit=False, other=True)])
  def test_no_start(self, kw):
    assert Drive().tick(**{'exit': True, **kw}) == (OFF, GENTLE)

  def test_ends_60_m_past_the_ramp_start(self):
    d = Drive(ramp=100.0)
    d.tick(exit=True)
    d.tick(exit=False)
    while d.pos <= 160.0:
      assert d.tick()[0] == 60
    assert d.tick()[0] == OFF and d.x.why == 'passed'

  def test_goes_on_after_the_blinker_stops(self):
    d = Drive(ramp=250.0)
    d.tick(exit=True)
    assert all(m == 60 for m, _ in d.run(8, exit=False))

  def test_the_nearest_ramp_counts(self):
    x = ExitSlow()
    ramps = [(-30.0, 2.0), (50.0, 40.0), (100.0, 5.0), (280.0, 5.0)]
    assert x.update(0.0, 80, True, False, ramps, False, MAIN, 0, 4, 0.0, 80)[0] == 60
    for i in range(1, 60):                                 # 60 m past the ramp at 100 m, not the one at 280 m
      out = x.update(i * DT, 80, False, False, [], False, MAIN, 0, 4, i * 3.0, 80)
      assert (out[0] == 60) is (i * 3.0 <= 160.0)

  def test_the_other_blinker_ends_it_at_once(self):
    d = Drive()
    d.run(1, exit=True)
    assert d.tick(exit=False, other=True) == (OFF, GENTLE) and d.x.why == 'other side'

  def test_hazard_lights_never_change_max(self):
    d = Drive(ramp=200.0)
    assert all(o == (OFF, GENTLE) for o in d.run(15, exit=True, other=True))

  def test_hazard_lights_are_no_signal_for_the_camera_or_the_firm_descent(self):
    d = Drive(ramp=None)
    d.run(2, exit=True, other=True)
    assert all(o == (OFF, GENTLE) for o in d.run(5, lanes=2, limit=40))

  def test_hazard_lights_during_step_1_do_not_end_it(self):
    """They are no signal of the other side either; the ramp start still ends it."""
    d = Drive()
    d.tick(exit=True)
    assert all(m == 60 for m, _ in d.run(3, other=True))


class TestGas:
  def test_gas_ends_step_1_until_a_new_signal(self):
    d = Drive(ramp=280.0, v=50.0)
    d.run(1, exit=True)
    assert d.tick(gas=True)[0] == OFF and d.x.why == 'gas'
    d.run(1)
    assert all(m == OFF for m, _ in d.run(4, gas=False)), 'a held blinker restarted it'
    assert all(m == OFF for m, _ in d.run(1.2, exit=False)), 'no blinker'
    assert d.tick(exit=True)[0] == OFF, 'a 1.4 s gap is still the same signal'
    d.run(1.4, exit=False)
    assert d.tick(exit=True)[0] == 60, 'a 1.6 s gap makes it a new one'

  def test_gas_before_the_ramp_is_in_range_does_not_block(self):
    d = Drive(ramp=340.0)
    d.run(1, exit=True, gas=True)
    assert d.max == OFF
    d.tick(gas=False)
    while d.ramp - d.pos > 300:
      d.tick()
    assert d.tick()[0] == 60

  def test_gas_in_step_2_only_suspends(self):
    d = on_the_ramp(lanes=2)
    assert all(o == (60, FIRM) for o in d.run(2, gas=True))
    assert d.tick(gas=False) == (60, FIRM)

  def test_gas_ends_the_camera_step_until_a_new_signal(self):
    d = Drive(ramp=None)
    d.run(1, exit=True)
    assert d.tick(lanes=2)[0] == 60
    assert d.tick(gas=True)[0] == OFF
    d.tick(gas=False, lanes=3)
    assert d.tick(lanes=2)[0] == OFF, 'held blinker'
    d.run(1.8, exit=False, lanes=3)
    d.tick(exit=True)
    assert d.tick(lanes=2)[0] == 60


class TestStep2:
  def test_the_ramp_match_starts_it_and_60_for_any_lane_count(self):
    d = Drive(ramp=150.0, lanes=4)
    d.tick(exit=True)
    d.to_ramp_start()
    assert d.tick(on_ramp=True) == (60, FIRM) and d.x.phase == 2 and d.x.why == 'ramp'
    assert d.tick(lanes=3) == (60, FIRM)
    assert d.tick(lanes=2) == (60, FIRM)
    assert d.tick(lanes=1) == (60, FIRM)

  @pytest.mark.parametrize('before,step', [(30.0, 2), (30.1, 1)])
  def test_at_most_30_m_before_the_ramp_start(self, before, step):
    d = Drive(ramp=150.0)
    d.tick(exit=True)
    d.tick(exit=False)
    d.pos = 150.0 - before
    d.tick(on_ramp=True)
    assert d.x.phase == step

  def test_never_without_step_1(self):
    d = Drive(ramp=50.0, lanes=2)
    assert all(o == (OFF, GENTLE) for o in d.run(5, on_ramp=True))
    assert all(o == (OFF, GENTLE) for o in d.run(5, exit=True)), 'a signal on the ramp starts nothing'

  def test_never_from_the_camera_step(self):
    d = Drive(ramp=None)
    d.tick(exit=True)
    d.tick(lanes=2)
    assert d.x.phase == 1
    assert d.tick(on_ramp=True) == (60, GENTLE) and d.x.phase == 1

  def test_ends_after_20_s(self):
    d = on_the_ramp(lanes=2)
    assert d.run(19.8)[-1] == (60, FIRM)
    assert d.run(0.6)[-1][0] == OFF and d.x.why == 'done'

  def test_a_held_or_repeated_blinker_on_the_ramp_changes_nothing(self):
    d = on_the_ramp(lanes=2)
    outs = d.run(4, exit=True) + d.run(3, exit=False) + d.run(3, exit=True)
    assert all(o == (60, FIRM) for o in outs)
    d.run(10)
    assert all(m == OFF for m, _ in d.run(10)), 'and starts nothing new after the 20 s'

  def test_ends_3_s_off_the_ramp_on_a_wide_road(self):
    d = on_the_ramp()
    assert all(m == 60 for m, _ in d.run(3.0, on_ramp=False, lanes=3, way=ANOTHER))
    assert d.run(0.4)[-1][0] == OFF and d.x.why == 'wide road'

  @pytest.mark.parametrize('kw', [dict(on_ramp=False, lanes=2), dict(on_ramp=True, lanes=4)])
  def test_a_narrow_road_or_a_ramp_match_holds_it(self, kw):
    d = on_the_ramp()
    d.run(10, way=ANOTHER, **kw)
    assert d.x.phase == 2

  def test_the_3_s_restart_when_the_ramp_match_returns(self):
    d = on_the_ramp()
    d.run(2.6, on_ramp=False, lanes=4, way=ANOTHER)
    d.tick(on_ramp=True)
    d.run(2.6, on_ramp=False)
    assert d.x.phase == 2

  def test_the_other_blinker_ends_it(self):
    d = on_the_ramp(lanes=2)
    assert d.tick(other=True)[0] == OFF and d.x.why == 'other side'


class TestBackToTheMainRoad:
  def test_one_false_ramp_match_with_two_lanes_is_over_within_two_queries(self):
    """五洲大道 at X610: the lane count never gets the car out of step 2, the map does."""
    d = Drive(ramp=30.0, lanes=2, v=60.0)
    d.run(1, exit=True)
    d.run(1, on_ramp=True)
    assert d.x.phase == 2 and d.out == (60, FIRM)
    d.run(1.0, on_ramp=False)                              # first query back on the main road
    assert d.x.phase == 2
    d.run(0.2)                                             # second
    assert d.x.phase == 1 and d.out == (60, GENTLE)

  def test_over_when_past_the_ramp(self):
    d = on_the_ramp(lanes=2, ramp=30.0)
    d.run(3)                                               # 60 m past the start by now
    d.run(2.2, on_ramp=False)
    assert d.x.phase == 0 and d.x.why == 'main road'

  def test_two_queries_in_a_row(self):
    d = on_the_ramp(lanes=2, ramp=30.0)
    for on_ramp in (False, True) * 4:
      d.run(1.0, on_ramp=on_ramp)
    assert d.x.phase == 2

  def test_ticks_of_one_query_count_once(self):
    d = on_the_ramp(lanes=2, ramp=30.0)
    for _ in range(40):                                    # 8 s, the query number stands still
      d.k = 5
      d.tick(on_ramp=False)
    assert d.x.phase == 2

  @pytest.mark.parametrize('before,after', [
    (('trunk', '', 3.0), ('trunk', '', 3.0)),              # a main road without a name
    (None, ('trunk', '', 3.0)),                            # not matched at the start
    (('trunk', 'A', 3.0), ('trunk', 'B', 3.0)),            # its name changes after the ramp start
    (('trunk', 'A', 3.0), None),                           # nothing matched
    (('trunk', 'A', 3.0), ('trunk_link', 'A', 3.0))])      # a ramp with the main road's name
  def test_without_the_same_name_the_20_s_limit_ends_it(self, before, after):
    d = on_the_ramp(lanes=2, way=before)
    d.run(19.8, on_ramp=False, way=after)
    assert d.x.phase == 2 and d.out == (60, FIRM)
    d.run(0.4)
    assert d.x.phase == 0

  def test_a_nameless_main_road_and_a_wide_road_end_it_by_the_lane_count(self):
    d = on_the_ramp(lanes=4, way=('trunk', '', 3.0))
    d.run(3.2, on_ramp=False)
    assert d.x.phase == 0 and d.x.why == 'wide road'

  def test_back_on_the_ramp(self):
    d = Drive(ramp=30.0, lanes=2, v=20.0)
    d.v = 50.0
    d.tick(exit=True)
    d.v = 10.0
    d.to_ramp_start(25.0)
    d.run(1, on_ramp=True)
    d.run(2.4, on_ramp=False)
    assert d.x.phase == 1
    assert d.tick(on_ramp=True) == (60, FIRM)


class TestCameraStep:
  def drive(self, **kw):
    return Drive(ramp=None, **kw)

  def test_lanes_fall_after_a_signal(self):
    d = self.drive()
    d.run(2, exit=True)
    assert d.run(3, exit=False)[-1] == (OFF, GENTLE)
    assert d.tick(lanes=2) == (60, GENTLE) and d.x.phase == 1 and d.x.why == 'camera'

  @pytest.mark.parametrize('wait,starts', [(6.8, True), (7.2, False)])
  def test_within_7_s_of_the_last_blinker_tick(self, wait, starts):
    d = self.drive()
    d.tick(exit=True)
    d.run(wait - DT, exit=False)
    assert (d.tick(lanes=2)[0] == 60) is starts

  @pytest.mark.parametrize('before,after,starts', [(3, 2, True), (4, 1, True), (4, 3, False), (2, 1, False), (2, 2, False)])
  def test_the_fall_is_from_3_or_more_to_2_or_fewer(self, before, after, starts):
    d = self.drive(lanes=before)
    d.run(1, exit=True)
    assert (d.tick(lanes=after)[0] == 60) is starts

  def test_the_first_lane_count_ever_is_no_fall(self):
    """E.g. a switch from manual with the blinker on, on a two-lane road."""
    assert self.drive(lanes=2).tick(exit=True) == (OFF, GENTLE)

  @pytest.mark.parametrize('kw', [dict(expressway=True), dict(gas=True), dict(v=49.9), dict(v=float('nan')),
                                  dict(other=True, exit=False), dict(on_ramp=True)])
  def test_no_start(self, kw):
    d = self.drive()
    d.run(1, exit=True)
    assert d.tick(lanes=2, **kw)[0] == OFF

  def test_not_without_a_signal(self):
    d = self.drive()
    d.run(1)
    assert d.tick(lanes=2)[0] == OFF

  def test_until_the_lanes_are_back(self):
    d = self.drive()
    d.run(1, exit=True)
    assert all(m == 60 for m, _ in d.run(3, lanes=2, exit=False))
    assert d.tick(lanes=3)[0] == OFF and d.x.why == 'lanes back'

  def test_at_most_5_s(self):
    d = self.drive()
    d.run(1, exit=True)
    assert all(m == 60 for m, _ in d.run(5, lanes=2))
    assert all(m == OFF for m, _ in d.run(3)[2:]) and d.x.why == 'time'

  @pytest.mark.parametrize('kw,why', [(dict(other=True, exit=False), 'other side'), (dict(expressway=True), 'expressway')])
  def test_ends(self, kw, why):
    d = self.drive()
    d.run(1, exit=True)
    assert d.tick(lanes=2)[0] == 60
    assert d.tick(**kw)[0] == OFF and d.x.why == why

  def test_lane_flicker_under_a_held_blinker(self):
    """Each fall starts it anew, each return ends it at once; 5 s is per start."""
    d = self.drive()
    d.run(1, exit=True)
    for lanes, m in ((2, 60), (3, OFF), (2, 60), (4, OFF), (3, OFF), (2, 60), (2, 60)):
      assert d.tick(lanes=lanes)[0] == m

  def test_a_passed_ramp_leaves_the_rest_of_the_camera_step(self):
    d = Drive(ramp=20.0)
    d.tick(exit=True)
    d.to_ramp_start(-50)
    d.tick(lanes=2, exit=False)
    while d.pos <= 80 + 4.5:
      d.tick()
    assert d.max == 60 and d.x.why == 'camera'


class TestFirmDescent:
  def drop(self, wait, to=40, **kw):
    """One exit-side blinker tick on a road without ramps, then the limit falls `wait` s later."""
    d = Drive(ramp=None, **kw)
    d.tick(exit=True)
    d.run(wait - DT, exit=False)
    return d, d.tick(limit=to)

  @pytest.mark.parametrize('wait,rate', [(9.9, FIRM), (10.1, GENTLE)])
  def test_a_limit_drop_within_10_s_of_the_signal(self, wait, rate):
    x = ExitSlow()
    x.update(0.0, 80, True, False, [], False, MAIN, 0, 4, 0.0, 80)
    t = 0.0
    while t + 2 < wait:
      t += 2
      assert x.update(t, 80, False, False, [], False, MAIN, 0, 4, 0.0, 80) == (OFF, GENTLE)
    assert x.update(wait, 80, False, False, [], False, MAIN, 0, 4, 0.0, 40) == (OFF, rate)

  def test_at_any_speed(self):
    assert self.drop(3, v=20.0)[1] == (OFF, FIRM)

  def test_no_signal_no_firm_descent(self):
    d = Drive(ramp=None)
    d.run(1)
    assert all(o == (OFF, GENTLE) for o in d.run(5, limit=40))

  def test_a_signal_after_the_drop_is_too_late(self):
    d = Drive(ramp=None)
    d.run(1)
    d.tick(limit=40)
    assert all(o == (OFF, GENTLE) for o in d.run(3, exit=True))

  def test_ends_when_the_limit_rises(self):
    d, out = self.drop(3)
    assert out[1] == FIRM and d.run(4)[-1][1] == FIRM
    assert d.tick(limit=60)[1] == GENTLE
    assert d.tick(limit=40)[1] == FIRM, 'the signal is still less than 10 s old'

  def test_ends_after_20_s(self):
    d, _ = self.drop(3)
    assert d.run(19.8)[-1][1] == FIRM and d.run(0.6)[-1][1] == GENTLE

  def test_a_signalled_drop_in_step_1_is_firm(self):
    d = Drive(ramp=290.0)
    d.run(1, exit=True)
    assert d.out == (60, GENTLE)
    assert d.tick(limit=40) == (60, FIRM)

  def test_does_not_change_max(self):
    assert self.drop(3)[1][0] == OFF


class TestClockAndGarbage:
  @pytest.mark.parametrize('jump', [-0.1, -500.0, MAX_GAP_S + 0.1, 3600.0])
  @pytest.mark.parametrize('make', [lambda: on_the_ramp(lanes=2), lambda: Drive()])
  def test_a_clock_jump_or_a_long_gap_forgets_everything(self, make, jump):
    d = make()
    d.tick(exit=True)
    assert d.max > 0
    d.t += jump - DT
    assert d.tick(exit=False, limit=40) == (OFF, GENTLE) and d.x.phase == 0 and d.x.why == 'gap'
    assert all(o == (OFF, GENTLE) for o in d.run(3, lanes=2)), 'an old signal survived the jump'

  def test_a_short_gap_is_ridden_out(self):
    d = on_the_ramp(lanes=2)
    d.t += MAX_GAP_S - 2 * DT
    assert d.tick() == (60, FIRM)

  def test_nan_speed_does_not_disturb_a_running_step(self):
    d = on_the_ramp(lanes=2)
    assert all(o == (60, FIRM) for o in d.run(1, v=float('nan')))

  def test_reset(self):
    d = on_the_ramp(lanes=2)
    d.x.reset()
    assert (d.x.phase, d.x.why) == (0, '')
    assert d.tick(on_ramp=True) == (OFF, GENTLE)

  def test_random_input_stays_inside_the_limits(self):
    """Whatever comes in: MAX 0 / 60, rate 0.5 / 0.8, never longer than allowed."""
    rng = random.Random(1)
    for _ in range(200):
      x, t, pos, two = ExitSlow(), 0.0, 0.0, 0.0
      for k in range(300):
        t += DT
        v = rng.choice([0, 49.9, 50, 80, float('nan')])
        lanes = rng.choice([1, 2, 3, 4])
        ramps = [(rng.uniform(-40, 400), rng.uniform(-15, 15)) for _ in range(rng.randint(0, 2))]
        way = rng.choice([MAIN, RAMP, None, ('trunk', '', 5.0)])
        mx, rate = x.update(t, v, rng.random() < .3, rng.random() < .05, ramps, rng.random() < .3, way, k // 5, lanes, pos,
                            rng.choice([40, 60, 80]), rng.random() < .1, rng.random() < .3)
        pos += 4
        two = two + DT if x.phase == 2 else 0.0
        assert mx in (0, 60) and rate in (0.5, 0.8) and (mx > 0) == (x.phase > 0)
        assert two <= 20.0 + 2 * DT


class Link:
  """OnRamp with one map query per second; a tick says what that query matched."""

  def __init__(self):
    self.x, self.t, self.k = OnRamp(), 1000.0, 0

  def tick(self, on=False, cls=None, fresh=True, step2=False, dt=DT):
    out = self.x.update(self.t, on, ('trunk_link' if on else '') if cls is None else cls, fresh, self.k // 5, step2)
    self.t += dt
    self.k += 1
    return out

  def run(self, seconds, **kw):
    return [self.tick(**kw) for _ in range(round(seconds / DT))]


def on_a_link():
  d = Link()
  assert d.run(3, on=True)[-1]
  return d


class TestOnRamp:
  def test_on_with_the_second_query_in_a_row(self):
    d = Link()
    assert not any(d.run(1, on=True))
    assert d.tick(on=True) is True

  def test_ticks_of_one_query_count_once(self):
    x = OnRamp()
    assert not any(x.update(i * DT, True, 'trunk_link', True, 1, False) for i in range(40))

  def test_one_false_match_does_nothing(self):
    d = Link()
    assert not any(d.run(1, on=True) + d.run(5, cls='trunk'))

  def test_two_matches_with_another_between_are_not_in_a_row(self):
    d = Link()
    assert not any(d.run(1, on=True) + d.run(1) + d.run(1, on=True))

  def test_one_match_is_enough_in_exit_step_2(self):
    assert Link().tick(on=True, step2=True) is True

  def test_off_10_s_after_the_last_ramp_tick(self):
    d = on_a_link()
    assert all(d.run(10.0 - DT))
    assert not d.run(0.6)[-1]

  def test_a_gap_in_the_match_does_not_flicker(self):
    d = on_a_link()
    assert all(d.run(8) + d.run(1, on=True) + d.run(8))

  def test_a_stale_context_in_step_2_keeps_it_and_the_10_s_run_from_its_last_tick(self):
    d = on_a_link()
    assert all(d.run(30, on=True, fresh=False, step2=True))
    assert all(d.run(10.0 - DT, fresh=False))
    assert not d.run(0.6, fresh=False)[-1]

  @pytest.mark.parametrize('cls', ['motorway', 'trunk', 'motorway_link', 'trunk_link', ''])
  def test_a_fast_road_or_no_match_does_not_end_it_early(self, cls):
    assert all(on_a_link().run(9, cls=cls))

  @pytest.mark.parametrize('step2', [False, True])
  @pytest.mark.parametrize('cls', ['primary', 'primary_link', 'secondary', 'tertiary', 'residential'])
  def test_a_fresh_match_of_a_slower_road_ends_it_at_once(self, cls, step2):
    d = on_a_link()
    assert d.tick(cls=cls, step2=step2) is False
    assert not any(d.run(2, step2=step2)), 'it stays off'
    assert not any(d.run(1, on=True)), 'two queries again'

  @pytest.mark.parametrize('cls', ['primary', 'tertiary'])
  def test_a_stale_match_of_a_slower_road_does_not_end_it(self, cls):
    assert all(on_a_link().run(5, cls=cls, fresh=False))

  @pytest.mark.parametrize('jump', [-0.1, -500.0, MAX_GAP_S + 0.1, 3600.0])
  def test_a_clock_jump_or_a_long_gap_forgets_everything(self, jump):
    d = on_a_link()
    d.t += jump - DT
    assert d.tick() is False
    assert not any(d.run(1, on=True)), 'two queries again'

  def test_a_short_gap_is_ridden_out(self):
    d = on_a_link()
    d.t += MAX_GAP_S - 2 * DT
    assert d.tick() is True

  def test_reset(self):
    d = on_a_link()
    d.x.reset()
    assert d.tick() is False
    assert not any(d.run(0.6, on=True))
