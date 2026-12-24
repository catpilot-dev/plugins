"""Tests for max_rule — the pure MAX rule and the VISION steadiness hold.

Spec: docs/superpowers/specs/2026-12-17-speedlimitd-max-block-design.md
"""
import os
import sys

import pytest

_PLUGINS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
if _PLUGINS_DIR not in sys.path:
  sys.path.insert(0, _PLUGINS_DIR)
_REPO_ROOT = os.path.dirname(_PLUGINS_DIR)
if _REPO_ROOT not in sys.path:
  sys.path.insert(0, _REPO_ROOT)

from plugins.speedlimitd import max_rule as mr  # noqa: E402


def cm(mode='speedlimitd', road=0, label='VISION', curve=0, set_kph=0, **kw):
  return mr.compute_max(mode, road, label, curve, set_kph, **kw)


class TestOffset:
  def test_offset_tiers(self):
    assert mr.offset_percent(79) == 15
    assert mr.offset_percent(80) == 10
    assert mr.offset_percent(30) == 15
    assert mr.offset_percent(120) == 10


class TestComputeMax:
  def test_osm_max(self):
    assert cm(road=80, label='OSM') == (88, 'OSM')

  def test_round_half_up(self):
    # 50 * 1.15 = 57.5 -> 58 (not banker's 58 by luck: 70*1.15 = 80.5 -> 81)
    assert cm(road=50, label='VISION') == (58, 'VISION')
    assert cm(road=70, label='VISION') == (81, 'VISION')

  def test_a_curve_cap_near_the_limit_does_not_drop_the_offset(self):
    assert cm(road=60, label='VISION', curve=69) == (69, 'VISION')
    assert cm(road=60, label='VISION', curve=68) == (68, 'CURVE')
    assert cm(road=60, label='VISION', curve=60) == (60, 'CURVE')

  def test_the_curve_cap_is_rounded_before_it_is_compared(self):
    assert cm(road=60, curve=68.4) == (68, 'CURVE')
    assert cm(road=60, curve=68.5) == (69, 'VISION')
    assert cm(mode='manual', set_kph=60, curve=59.5) == (0, 'MANUAL')
    assert cm(mode='manual', set_kph=60, curve=59.4) == (59, 'CURVE')

  def test_curve_cap_speedlimitd(self):
    assert cm(road=80, label='OSM', curve=50) == (50, 'CURVE')

  def test_curve_cap_above_road_max_ignored(self):
    # road 80 -> MAX 88; a cap of 90 does not bind
    assert cm(road=80, label='OSM', curve=90) == (88, 'OSM')

  def test_curve_cap_equal_road_max_is_road(self):
    assert cm(road=80, label='OSM', curve=88) == (88, 'OSM')

  def test_curve_cap_no_road_limit(self):
    assert cm(road=0, curve=60) == (60, 'CURVE')

  def test_no_limit(self):
    assert cm(road=0) == (0, 'MANUAL')

  def test_manual_curve_vs_set_speed(self):
    assert cm(mode='manual', set_kph=100, curve=75) == (75, 'CURVE')

  def test_manual_curve_above_set_speed(self):
    assert cm(mode='manual', set_kph=70, curve=75) == (0, 'MANUAL')

  def test_manual_no_curve(self):
    assert cm(mode='manual', road=80, label='OSM', set_kph=100) == (0, 'MANUAL')


class TestRampMax:
  @pytest.mark.parametrize('road', [40, 50])
  def test_a_guess_of_40_or_more_is_at_least_60(self, road):
    assert cm(road=road, label='VISION', ramp=True) == (60, 'VISION')
    assert mr.ramp_raises(road, 'VISION') is True

  @pytest.mark.parametrize('road,label,expected', [
    (30, 'VISION', 35), (40, 'OSM', 46), (50, 'OSM', 58), (60, 'VISION', 69), (80, 'VISION', 88)])
  def test_not_raised(self, road, label, expected):
    assert cm(road=road, label=label, ramp=True) == (expected, label)
    assert mr.ramp_raises(road, label) is False

  def test_not_off_a_ramp(self):
    assert cm(road=40, label='VISION') == (46, 'VISION')

  def test_a_curve_cap_below_60_wins(self):
    assert cm(road=40, ramp=True, curve=59) == (59, 'CURVE')
    assert cm(road=40, ramp=True, curve=60) == (60, 'VISION')
    assert cm(road=40, ramp=True, curve=46) == (46, 'CURVE')

  def test_the_exit_max_is_compared_with_the_raised_max(self):
    assert cm(road=40, ramp=True, exit_max_kph=60) == (60, 'VISION')
    assert cm(road=40, ramp=True, exit_max_kph=50) == (50, 'EXIT')

  def test_no_road_limit_and_manual(self):
    assert cm(road=0, ramp=True) == (0, 'MANUAL')
    assert cm(mode='manual', road=40, set_kph=50, ramp=True) == (0, 'MANUAL')
    assert cm(mode='manual', road=40, set_kph=80, curve=55, ramp=True) == (55, 'CURVE')


class TestExitMax:
  def test_below_the_road_max(self):
    assert cm(road=80, label='OSM', exit_max_kph=60) == (60, 'EXIT')
    assert cm(road=60, exit_max_kph=60) == (60, 'EXIT')              # road MAX 69

  @pytest.mark.parametrize('road,exit_max', [(40, 60), (40, 46), (50, 60)])
  def test_at_or_above_the_road_max_it_changes_nothing(self, road, exit_max):
    assert cm(road=road, exit_max_kph=exit_max) == cm(road=road)

  def test_none(self):
    assert cm(road=80, label='OSM', exit_max_kph=0) == (88, 'OSM')

  @pytest.mark.parametrize('curve,expected', [(59, (59, 'CURVE')), (60, (60, 'EXIT')), (61, (60, 'EXIT')), (75, (60, 'EXIT'))])
  def test_only_a_lower_curve_cap_wins(self, curve, expected):
    assert cm(road=80, curve=curve, exit_max_kph=60) == expected

  def test_not_in_manual_mode(self):
    assert cm(mode='manual', road=80, set_kph=100, exit_max_kph=46) == (0, 'MANUAL')
    assert cm(mode='manual', road=80, set_kph=100, curve=70, exit_max_kph=46) == (70, 'CURVE')

  def test_not_without_a_road_limit(self):
    assert cm(road=0, exit_max_kph=60) == (0, 'MANUAL')

  def test_nan_is_none(self):
    assert cm(road=80, exit_max_kph=float('nan')) == (88, 'VISION')

  def test_manual_ignores_road_limit(self):
    assert cm(mode='manual', road=60, set_kph=100, curve=0) == (0, 'MANUAL')


class TestVisionHold:
  def test_first_value_passes(self):
    h = mr.VisionHold(3.0)
    assert h.update(60, 'VISION', 0.0) == (60, 'VISION')

  def test_vision_rise_after_hold(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'VISION', 0.0)
    t = 1.0
    assert h.update(80, 'VISION', t) == (60, 'VISION')
    assert h.update(80, 'VISION', t + 2.9) == (60, 'VISION')
    assert h.update(80, 'VISION', t + 3.0) == (80, 'VISION')

  def test_vision_drop_after_hold(self):
    h = mr.VisionHold(3.0)
    h.update(80, 'VISION', 0.0)
    assert h.update(60, 'VISION', 1.0) == (80, 'VISION')
    assert h.update(60, 'VISION', 3.9) == (80, 'VISION')
    assert h.update(60, 'VISION', 4.0) == (60, 'VISION')

  def test_vision_flicker_ignored_both_ways(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'VISION', 0.0)
    # up-flicker 2 s, then back
    assert h.update(80, 'VISION', 1.0) == (60, 'VISION')
    assert h.update(80, 'VISION', 2.5) == (60, 'VISION')
    assert h.update(60, 'VISION', 3.0) == (60, 'VISION')
    # the earlier excursion must not carry its timer into a later one
    assert h.update(80, 'VISION', 3.5) == (60, 'VISION')
    assert h.update(80, 'VISION', 6.0) == (60, 'VISION')
    # down-flicker
    assert h.update(40, 'VISION', 7.0) == (60, 'VISION')
    assert h.update(60, 'VISION', 8.5) == (60, 'VISION')
    assert h.update(60, 'VISION', 20.0) == (60, 'VISION')

  def test_rise_applies_the_lowest_raw_seen_in_the_window(self):
    """Gate 2: the window is 'continuously ABOVE the applied value', not 'the same candidate':
    a rise through 80 then 100 applies the lowest seen once it has held above for hold_s."""
    h = mr.VisionHold(3.0)
    h.update(60, 'VISION', 0.0)
    h.update(80, 'VISION', 1.0)
    assert h.update(100, 'VISION', 3.5) == (60, 'VISION')
    assert h.update(100, 'VISION', 3.9) == (60, 'VISION')
    assert h.update(100, 'VISION', 4.0) == (80, 'VISION')      # above 60 continuously since 1.0: lowest seen = 80

  def test_drop_applies_the_highest_raw_seen_in_the_window(self):
    h = mr.VisionHold(3.0)
    h.update(100, 'VISION', 0.0)
    h.update(80, 'VISION', 1.0)
    h.update(60, 'VISION', 2.0)
    assert h.update(60, 'VISION', 3.9) == (100, 'VISION')
    assert h.update(60, 'VISION', 4.0) == (80, 'VISION')       # below 100 continuously since 1.0: highest seen = 80

  def test_staircase_drop_applies_after_hold(self):
    """80 -> 70 -> 60, steps 2 s apart: the first value below applies hold_s after the raw first
    went below (not after the LAST step), then 60 hold_s after it went below 70."""
    h = mr.VisionHold(3.0)
    h.update(80, 'VISION', 0.0)
    out = {}
    for k in range(0, 121):
      t = k * 0.1
      raw = 80 if t < 2.0 else (70 if t < 4.0 else 60)
      out[round(t, 1)] = h.update(raw, 'VISION', t)
    assert out[4.9] == (80, 'VISION')
    assert out[5.0] == (70, 'VISION')            # first below at t=2.0; window max = 70
    assert out[6.9] == (70, 'VISION')
    assert out[7.0] == (60, 'VISION')            # below 70 since t=4.0
    assert out[12.0] == (60, 'VISION')

  def test_staircase_rise_applies_after_hold(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'VISION', 0.0)
    out = {}
    for k in range(0, 121):
      t = k * 0.1
      raw = 60 if t < 2.0 else (70 if t < 4.0 else 80)
      out[round(t, 1)] = h.update(raw, 'VISION', t)
    assert out[4.9] == (60, 'VISION')
    assert out[5.0] == (70, 'VISION')
    assert out[7.0] == (80, 'VISION')

  def test_applied_never_lags_a_steady_raw_by_more_than_the_hold(self):
    """Any steady raw value is applied at most hold_s after it started, however the path got there."""
    h = mr.VisionHold(3.0)
    t = 0.0
    h.update(100, 'VISION', t)
    for raw in (90, 70, 95, 50, 60, 40):                       # a jittery descent: no value steady 3 s
      for _ in range(10):
        t += 0.2
        h.update(raw, 'VISION', t)
    for _ in range(40):
      t += 0.1
      out = h.update(40, 'VISION', t)
    assert out == (40, 'VISION')

  def test_equal_value_resets_both_windows(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'VISION', 0.0)
    h.update(80, 'VISION', 1.0)
    h.update(60, 'VISION', 3.5)                                 # back to the applied value
    assert h.update(80, 'VISION', 4.0) == (60, 'VISION')
    assert h.update(80, 'VISION', 6.9) == (60, 'VISION')
    assert h.update(80, 'VISION', 7.0) == (80, 'VISION')

  def test_osm_change_immediate(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'OSM', 0.0)
    assert h.update(80, 'OSM', 0.2) == (80, 'OSM')
    assert h.update(50, 'OSM', 0.4) == (50, 'OSM')

  def test_osm_to_vision_is_held_vision_to_osm_is_not(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'OSM', 0.0)
    assert h.update(70, 'VISION', 1.0) == (60, 'OSM')
    assert h.update(70, 'VISION', 4.0) == (70, 'VISION')
    assert h.update(60, 'OSM', 4.2) == (60, 'OSM')

  def test_osm_cancels_pending_vision(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'VISION', 0.0)
    h.update(80, 'VISION', 1.0)
    assert h.update(60, 'OSM', 2.0) == (60, 'OSM')
    assert h.update(60, 'VISION', 2.5) == (60, 'OSM')   # label change is a held change


class TestDefaultHold:
  def test_the_default_vision_hold_is_3_seconds(self):
    """5bb (2026-12-17): 4.5 s felt slow; 3.0 s plus the same-name guard keeps today's false-drop count."""
    assert mr.VISION_HOLD_S == 3.0
    h = mr.VisionHold()
    h.update(80, 'VISION', 0.0)
    assert h.update(60, 'VISION', 1.0) == (80, 'VISION')
    assert h.update(60, 'VISION', 3.9) == (80, 'VISION')
    assert h.update(60, 'VISION', 4.0) == (60, 'VISION')


class TestSameNameGuard:
  """5bb (2026-12-17): a VISION DROP is ignored while the matched road name is unchanged since the
  current limit was applied, for at most NAME_GUARD_S of continuous raw drop. Unknown / empty name at
  either end: no guard. A name change releases it. Rises and OSM are untouched."""

  def _h(self, hold=3.0, guard=15.0):
    h = mr.VisionHold(hold, name_guard_s=guard)
    h.update(80, 'VISION', 0.0, 'A')
    return h

  def _run(self, h, raw, name, t0, t1, step=0.2):
    out = None
    t = t0
    while t <= t1 + 1e-9:
      out = h.update(raw, 'VISION', t, name)
      t += step
    return out

  def test_same_name_flip_of_10_s_is_blocked(self):
    h = self._h()
    assert self._run(h, 40, 'A', 1.0, 11.0) == (80, 'VISION')       # 10 s of 4 -> 2 lanes on the same road
    assert h.update(80, 'VISION', 11.2, 'A') == (80, 'VISION')       # and back: never dropped
    assert h.guard_remaining == 0.0

  def test_blocked_drop_reports_the_remaining_time(self):
    h = self._h()
    self._run(h, 40, 'A', 1.0, 6.0)
    assert 0 < h.guard_remaining <= mr.NAME_GUARD_S
    assert h.guard_remaining == pytest.approx(15.0 - (6.0 - 1.0), abs=0.25)

  def test_same_name_drop_persisting_applies_at_about_15_s(self):
    h = self._h()
    assert self._run(h, 40, 'A', 1.0, 15.8) == (80, 'VISION')
    assert h.update(40, 'VISION', 16.0, 'A') == (40, 'VISION')       # 15 s after the raw first went below
    assert h.guard_remaining == 0.0

  def test_a_name_change_releases_at_once_subject_to_the_hold(self):
    h = self._h()
    self._run(h, 40, 'A', 1.0, 2.8)
    assert h.update(40, 'VISION', 3.0, 'B') == (80, 'VISION')        # name changed, hold (3 s from 1.0) not yet met
    assert h.update(40, 'VISION', 4.0, 'B') == (40, 'VISION')        # hold met: applies with no 15 s wait

  def test_a_name_change_during_a_long_guard_applies_immediately(self):
    h = self._h()
    self._run(h, 40, 'A', 1.0, 9.0)
    assert h.update(40, 'VISION', 9.2, 'B') == (40, 'VISION')

  @pytest.mark.parametrize('applied_name,raw_name', [('', 'A'), ('A', ''), ('', '')])
  def test_unknown_name_at_either_end_is_the_normal_hold(self, applied_name, raw_name):
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(80, 'VISION', 0.0, applied_name)
    assert self._run(h, 40, raw_name, 1.0, 3.8) == (80, 'VISION')
    assert h.update(40, 'VISION', 4.0, raw_name) == (40, 'VISION')

  def test_rises_are_unaffected(self):
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(60, 'VISION', 0.0, 'A')
    assert self._run(h, 80, 'A', 1.0, 3.8) == (60, 'VISION')
    assert h.update(80, 'VISION', 4.0, 'A') == (80, 'VISION')

  def test_osm_is_unaffected(self):
    h = self._h()
    assert h.update(60, 'OSM', 1.0, 'A') == (60, 'OSM')               # OSM drop: at once, same name
    assert h.update(40, 'OSM', 1.2, 'A') == (40, 'OSM')

  def test_the_name_is_taken_when_the_limit_is_applied(self):
    h = self._h()
    assert self._run(h, 60, 'B', 1.0, 4.2) == (60, 'VISION')         # a drop on a new road (name changed): applied as B
    assert self._run(h, 40, 'B', 5.0, 12.0) == (60, 'VISION')        # same name B since then: guarded
    assert h.update(40, 'VISION', 20.1, 'B') == (40, 'VISION')       # 15 s after 5.0 -> expiry (5.0 + 15 = 20.0)

  def test_limit_applied_with_an_empty_name_then_the_name_appears(self):
    """5bd seg 4 @49.8: the 80 was applied while the OSM way was not matched (name empty); the road
    got its name afterwards. While raw == applied the guard's name follows, so a same-name flip is held."""
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(80, 'VISION', 0.0, '')
    for t in (0.2, 0.4, 5.0, 8.0):
      h.update(80, 'VISION', t, '杨高北路')                              # raw == applied, name now known
    assert self._run(h, 40, '杨高北路', 9.0, 19.0) == (80, 'VISION')     # a 10 s lane flip on the same road
    assert h.update(80, 'VISION', 19.2, '杨高北路') == (80, 'VISION')

  def test_the_name_follows_the_car_onto_a_new_road_once_steady(self):
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(80, 'VISION', 0.0, 'A')
    for t in (5.0, 6.0, 7.0, 8.2):
      h.update(80, 'VISION', t, 'B')                                    # B for > hold_s with raw == applied
    assert self._run(h, 40, 'B', 9.0, 15.0) == (80, 'VISION')           # guarded as B
    h2 = mr.VisionHold(3.0, name_guard_s=15.0)
    h2.update(80, 'VISION', 0.0, 'A')
    for t in (5.0, 6.0, 7.0, 8.2):
      h2.update(80, 'VISION', t, 'B')
    assert self._run(h2, 40, 'A', 9.0, 11.8) == (80, 'VISION')
    assert h2.update(40, 'VISION', 12.0, 'A') == (40, 'VISION')         # not the current road's name: the normal hold

  def test_a_name_flicker_does_not_rewrite_the_remembered_name(self):
    """5bd: 金海路 -> 金京路 -> 金海路 blips while the limit holds must not unguard the road."""
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(80, 'VISION', 0.0, 'A')
    for t in (1.0, 2.0, 3.0, 4.0, 5.0):
      h.update(80, 'VISION', t, 'A')
    h.update(80, 'VISION', 5.2, 'X')                                    # a one-tick adjacent-way blip
    h.update(80, 'VISION', 5.4, 'A')
    assert self._run(h, 40, 'A', 6.0, 12.0) == (80, 'VISION')

  def test_an_empty_name_blip_at_the_moment_of_the_drop_has_no_guard(self):
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(80, 'VISION', 0.0, 'A')
    h.update(80, 'VISION', 0.4, 'A')
    assert self._run(h, 40, 'A', 1.0, 3.8) == (80, 'VISION')
    assert h.update(40, 'VISION', 4.0, '') == (40, 'VISION')            # empty now: exits are unnamed, release at once

  def test_an_empty_name_does_not_erase_the_remembered_name(self):
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(80, 'VISION', 0.0, 'A')
    h.update(80, 'VISION', 0.4, '')                                     # a blip while raw == applied
    assert self._run(h, 40, 'A', 1.0, 8.0) == (80, 'VISION')            # still guarded as A

  # --- lane-change release (user rule 2026-12-18): exits / ramps ---------------------------------

  def _drop(self, h, name='A', t0=1.0, t1=12.0, lc_at=None, step=0.2):
    """Raw 40 from t0 to t1; lane_change=True at the sample times listed in lc_at (a set of rounded times)."""
    out, t = None, t0
    while t <= t1 + 1e-9:
      out = h.update(40, 'VISION', t, name, lane_change=(round(t, 1) in (lc_at or ())))
      t += step
    return out

  def test_a_lane_change_before_the_raw_drop_releases_the_guard(self):
    """Blinker 2 s before the raw drop first appears: exit / ramp, regardless of the road name."""
    h = self._h()
    h.update(80, 'VISION', 0.4, 'A', lane_change=True)               # 0.6 s before the drop starts at 1.0
    assert self._drop(h, t0=1.0, t1=3.8) == (80, 'VISION')            # hold not yet met
    assert h.update(40, 'VISION', 4.0, 'A') == (40, 'VISION')         # normal 3 s hold, no 15 s guard
    assert h.last_release == 'lane_change'

  def test_a_lane_change_during_the_guard_releases_at_once(self):
    h = self._h()
    assert self._drop(h, t0=1.0, t1=8.0) == (80, 'VISION')            # guarded (hold met at 4.0)
    assert h.guard_remaining > 0
    assert h.update(40, 'VISION', 8.2, 'A', lane_change=True) == (40, 'VISION')
    assert h.last_release == 'lane_change'

  def test_a_lane_change_older_than_3_s_before_the_drop_does_not_count(self):
    h = self._h()
    h.update(80, 'VISION', 0.2, 'A', lane_change=True)
    for t in (1.0, 2.0, 3.0, 3.9):                                     # drop starts at 4.2: 4 s after the last lane change
      h.update(80, 'VISION', t, 'A')
    assert self._drop(h, t0=4.2, t1=12.0) == (80, 'VISION')
    assert h.last_release == ''

  def test_the_window_edge_is_3_s_before_the_drop_start(self):
    h = self._h()
    h.update(80, 'VISION', 0.4, 'A', lane_change=True)
    h.update(80, 'VISION', 3.0, 'A')
    assert self._drop(h, t0=3.4, t1=6.2) == (80, 'VISION')            # 3.0 s exactly: inside
    assert h.update(40, 'VISION', 6.4, 'A') == (40, 'VISION')
    assert h.last_release == 'lane_change'

  def test_no_lane_change_the_guard_still_blocks(self):
    h = self._h()
    assert self._drop(h) == (80, 'VISION')

  def test_release_reasons(self):
    h = self._h()                                                        # name change
    self._drop(h, t0=1.0, t1=3.8)
    assert h.update(40, 'VISION', 4.0, 'B') == (40, 'VISION') and h.last_release == 'name_change'
    h = self._h()                                                        # empty current name
    self._drop(h, t0=1.0, t1=3.8)
    assert h.update(40, 'VISION', 4.0, '') == (40, 'VISION') and h.last_release == 'empty_name'
    h = self._h()                                                        # expiry
    self._drop(h, t0=1.0, t1=15.8)
    assert h.update(40, 'VISION', 16.0, 'A') == (40, 'VISION') and h.last_release == 'expiry'

  def test_no_release_reason_without_a_guard_to_release(self):
    h = mr.VisionHold(3.0)                                               # guard off
    h.update(80, 'VISION', 0.0, 'A')
    self._drop(h, t0=1.0, t1=3.8)
    assert h.update(40, 'VISION', 4.0, 'A') == (40, 'VISION') and h.last_release == ''
    h = mr.VisionHold(3.0, name_guard_s=15.0)                            # applied name unknown: nothing to release
    h.update(80, 'VISION', 0.0, '')
    self._drop(h, t0=1.0, t1=3.8)
    assert h.update(40, 'VISION', 4.0, 'A') == (40, 'VISION') and h.last_release == ''

  def test_rises_are_not_affected_by_lane_changes(self):
    h = mr.VisionHold(3.0, name_guard_s=15.0)
    h.update(60, 'VISION', 0.0, 'A', lane_change=True)
    assert self._run(h, 80, 'A', 1.0, 3.8) == (60, 'VISION')
    assert h.update(80, 'VISION', 4.0, 'A') == (80, 'VISION') and h.last_release == ''

  def test_default_lane_window_is_3_s(self):
    assert mr.LANE_CHANGE_WINDOW_S == 3.0

  def test_the_guard_can_be_switched_off(self):
    h = mr.VisionHold(3.0)
    h.update(80, 'VISION', 0.0, 'A')
    assert self._run(h, 40, 'A', 1.0, 3.8) == (80, 'VISION')
    assert h.update(40, 'VISION', 4.0, 'A') == (40, 'VISION')

  def test_calls_without_a_name_keep_the_old_behaviour(self):
    h = mr.VisionHold(3.0)
    h.update(80, 'VISION', 0.0)
    assert h.update(40, 'VISION', 1.0) == (80, 'VISION')
    assert h.update(40, 'VISION', 4.0) == (40, 'VISION')

  def test_default_guard_is_15_s(self):
    assert mr.NAME_GUARD_S == 15.0
