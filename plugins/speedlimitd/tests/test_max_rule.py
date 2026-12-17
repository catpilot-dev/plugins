"""Tests for max_rule — the pure MAX rule and the VISION steadiness hold.

Spec: docs/superpowers/specs/2026-12-17-speedlimitd-max-block-design.md
"""
import os
import sys

_PLUGINS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
if _PLUGINS_DIR not in sys.path:
  sys.path.insert(0, _PLUGINS_DIR)
_REPO_ROOT = os.path.dirname(_PLUGINS_DIR)
if _REPO_ROOT not in sys.path:
  sys.path.insert(0, _REPO_ROOT)

from plugins.speedlimitd import max_rule as mr  # noqa: E402


def cm(mode='speedlimitd', road=0, label='VISION', capped=False, curve=0, set_kph=0):
  return mr.compute_max(mode, road, label, capped, curve, set_kph)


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

  def test_safety_capped_no_offset(self):
    assert cm(road=60, label='VISION', capped=True) == (60, 'VISION')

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

  def test_candidate_change_restarts_the_hold(self):
    h = mr.VisionHold(3.0)
    h.update(60, 'VISION', 0.0)
    h.update(80, 'VISION', 1.0)
    assert h.update(100, 'VISION', 3.5) == (60, 'VISION')   # 80 never held 3 s
    assert h.update(100, 'VISION', 6.4) == (60, 'VISION')
    assert h.update(100, 'VISION', 6.5) == (100, 'VISION')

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
