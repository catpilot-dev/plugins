"""Auto Lane Change: the third-flash trigger, everything that cancels it, and the desire.lane_change_confirm hook.

One update() = one model frame (0.05 s). A signal is written as a run of frames; the frame on which the blinker first
shows in carState is t = 0, so the trigger (1.28 s) falls on the frame at 1.30 s."""
import json
import os
import random
import subprocess
import sys
from types import SimpleNamespace

import pytest

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

import auto_lane_change as alc
from auto_lane_change import AutoLaneChange

FAST = 80 / 3.6
TRIGGER = 26  # frame index of the start: 1.30 s


def n(seconds):
  return round(seconds / 0.05)


def feed(a, frames, left=False, right=False, v=FAST, brake=False, lat=True, enabled=True):
  """`frames` identical updates; returns the indices on which update() said True."""
  out = [a.update(enabled, left, right, v, brake, lat) for _ in range(frames)]
  assert all(type(x) is bool for x in out)
  return [i for i, x in enumerate(out) if x]


@pytest.fixture
def a():
  a = AutoLaneChange()
  assert feed(a, n(5)) == []  # 5 s without a signal
  return a


def side(name):
  return {'left': name == 'left', 'right': name == 'right'}


BOTH = pytest.mark.parametrize('s', ['left', 'right'])


class TestTrigger:
  @BOTH
  def test_starts_once_at_the_end_of_the_third_flash(self, a, s):
    assert feed(a, n(1.25) + 1, **side(s)) == []     # up to and including 1.25 s
    assert feed(a, 1, **side(s)) == [0]              # 1.30 s
    assert feed(a, n(1.5), **side(s)) == []

  def test_constant_is_three_flashes_from_the_first_frame(self):
    """The blinker shows in carState one flash (0.64 s) after the first CAN frame: 0.64 + 1.28 = 3 * 0.64. Law: at least three."""
    assert alc.AUTO_AFTER_S == pytest.approx(2 * 0.64)
    assert TRIGGER * alc.DT >= alc.AUTO_AFTER_S > (TRIGGER - 1) * alc.DT

  def test_held_signal_starts_only_once(self, a):
    assert feed(a, n(30), left=True) == [TRIGGER]

  def test_two_flicks_in_a_row_to_the_same_side_start_twice(self, a):
    assert feed(a, n(2.6), left=True) == [TRIGGER]
    assert feed(a, n(0.65)) == []
    assert feed(a, n(2.6), left=True) == [TRIGGER]

  def test_each_flick_is_counted_from_zero(self, a):
    for _ in range(4):
      assert feed(a, TRIGGER, right=True) == []  # off again one frame before the trigger
      assert feed(a, 1) == []

  def test_one_frame_gap_restarts_the_count(self, a):
    assert feed(a, n(1.0), left=True) == []
    assert feed(a, 1) == []
    assert feed(a, n(3), left=True) == [TRIGGER]


class TestSpeed:
  def test_floor_is_50_kmh_at_the_trigger(self, a):
    assert feed(a, n(2), left=True, v=50 / 3.6) == [TRIGGER]

  def test_just_below_the_floor(self, a):
    assert feed(a, n(2), left=True, v=49.9 / 3.6) == []

  def test_only_the_speed_at_the_trigger_counts(self, a):
    assert feed(a, TRIGGER, left=True, v=40 / 3.6) == []
    assert feed(a, 1, left=True, v=50 / 3.6) == [0]

  def test_too_slow_at_the_trigger_is_final_for_this_signal(self, a):
    assert feed(a, TRIGGER, left=True, v=60 / 3.6) == []
    assert feed(a, 1, left=True, v=49.9 / 3.6) == []
    assert feed(a, n(5), left=True, v=60 / 3.6) == []

  def test_nan_speed(self, a):
    assert feed(a, n(5), left=True, v=float('nan')) == []


CANCEL = {
  'brake': {'left': True, 'brake': True},
  'steering control off': {'left': True, 'lat': False},
  'hazard lights': {'left': True, 'right': True},
  'other blinker': {'right': True},
  'toggle off': {'left': True, 'enabled': False},
}


class TestCancel:
  @pytest.mark.parametrize('what', CANCEL.values(), ids=CANCEL.keys())
  @pytest.mark.parametrize('at', [0, 1, 12, TRIGGER - 1, TRIGGER])
  def test_one_frame_cancels_until_the_next_signal(self, a, what, at):
    """On any frame of the count, from the first frame of the signal to the trigger itself."""
    assert feed(a, at, left=True) == []
    assert feed(a, 1, **what) == []
    assert feed(a, n(10), left=True) == []   # signal held: never again
    assert feed(a, n(3.1)) == []
    assert feed(a, n(2), left=True) == [TRIGGER]

  def test_blinker_off_before_the_trigger(self, a):
    assert feed(a, TRIGGER, left=True) == []
    assert feed(a, n(10)) == []

  def test_blinker_already_on_when_steering_control_starts(self, a):
    assert feed(a, n(1), left=True, lat=False) == []
    assert feed(a, n(10), left=True) == []

  def test_blinker_already_on_at_the_first_call(self):
    assert feed(AutoLaneChange(), n(10), left=True) == []

  def test_blinker_already_on_when_the_toggle_is_switched_on(self, a):
    assert feed(a, n(1), left=True, enabled=False) == []
    assert feed(a, n(10), left=True) == []

  def test_steering_control_and_blinker_in_the_same_frame(self, a):
    assert feed(a, n(2), lat=False) == []
    assert feed(a, n(2), left=True) == [TRIGGER]

  def test_hazard_lights_alone(self, a):
    assert feed(a, n(10), left=True, right=True) == []

  def test_one_blinker_left_over_from_the_hazard_lights_is_not_a_new_signal(self, a):
    """No idle CAN frame announces it, so its flashes cannot be counted."""
    assert feed(a, n(10), left=True, right=True) == []
    assert feed(a, n(10), left=True) == []

  def test_toggle_off_never_starts(self, a):
    assert feed(a, n(10), left=True, enabled=False) == []


class TestOtherSide:
  @BOTH
  def test_switched_without_a_gap(self, a, s):
    o = 'right' if s == 'left' else 'left'
    assert feed(a, n(0.65), **side(s)) == []
    assert feed(a, n(10), **side(o)) == []

  @BOTH
  @pytest.mark.parametrize('gap,starts', [(0.05, False), (0.5, False), (2.9, False), (3.0, False), (3.1, True)])
  def test_after_a_gap(self, a, s, gap, starts):
    o = 'right' if s == 'left' else 'left'
    assert feed(a, n(0.65), **side(s)) == []
    assert feed(a, n(gap)) == []
    assert feed(a, n(10), **side(o)) == ([TRIGGER] if starts else [])  # a blocked signal stays blocked when held past 3 s

  def test_also_after_a_signal_that_started_a_change(self, a):
    assert feed(a, n(2.6), left=True) == [TRIGGER]
    assert feed(a, n(1)) == []
    assert feed(a, n(5), right=True) == []

  def test_also_when_the_first_signal_came_without_steering_control_or_toggle(self, a):
    for kw in ({'lat': False}, {'enabled': False}, {'brake': True}, {'v': 5.}):
      assert feed(a, n(1), left=True, **kw) == []
      assert feed(a, n(1)) == []
      assert feed(a, n(3), right=True) == []
      assert feed(a, n(5)) == []

  def test_original_side_right_after_a_blip_to_the_other_side(self, a):
    """Cancelled too far and pushed back: left, right, left within 3 s. The driver confirms this one."""
    assert feed(a, n(0.65), left=True) == []
    assert feed(a, n(0.65), right=True) == []
    assert feed(a, n(0.65)) == []
    assert feed(a, n(3), left=True) == []

  def test_repeated_blips_to_the_other_side_within_3_s(self, a):
    assert feed(a, n(0.65), left=True) == []
    assert feed(a, n(0.2)) == []
    assert feed(a, n(0.65), right=True) == []
    assert feed(a, n(0.2)) == []
    assert feed(a, n(3), right=True) == []

  def test_after_hazard_lights_both_sides_wait_3_s(self, a):
    for s in ('left', 'right'):
      assert feed(a, n(2), left=True, right=True) == []
      assert feed(a, n(2.9)) == []
      assert feed(a, n(3), **side(s)) == []
      assert feed(a, n(2), left=True, right=True) == []
      assert feed(a, n(3.1)) == []
      assert feed(a, n(3), **side(s)) == [TRIGGER]
      assert feed(a, n(5)) == []


def test_random_drives_against_the_written_rules():
  """Judge every start from the raw history alone; also expect a start whenever all rules hold."""
  rng, starts = random.Random(1), 0
  for _ in range(300):
    a, hist = AutoLaneChange(), []
    while len(hist) < 1200:
      left, right = rng.choice([(0, 0)] * 3 + [(1, 0), (0, 1)] * 3 + [(1, 1)])
      for _ in range(rng.choice([1, 5, 20, 27, 40, 70, 90])):
        f = SimpleNamespace(on=rng.random() > .002, left=bool(left), right=bool(right), v=rng.choice([49.9, 50., 90.]) / 3.6,
                            brake=rng.random() < .004, lat=rng.random() > .004)
        hist.append(f)
        got = a.update(f.on, f.left, f.right, f.v, f.brake, f.lat)
        w = hist[-(TRIGGER + 1):]
        first = len(hist) - len(w)
        want = (first > 0 and not (hist[first - 1].left or hist[first - 1].right) and
                all(x.on and x.lat and not x.brake and (x.left, x.right) == (f.left, f.right) and x.left != x.right for x in w) and
                not any(x.right if f.left else x.left for x in hist[max(0, first - n(3) - 1):first]) and f.v >= 50 / 3.6)
        assert got == want, len(hist)
        starts += got
  assert starts > 100


class TestHook:
  @pytest.fixture(autouse=True)
  def fresh(self, monkeypatch, tmp_path):
    monkeypatch.setattr(alc, '_PLUGIN_DIR', str(tmp_path))
    monkeypatch.setattr(alc, '_auto', AutoLaneChange())
    monkeypatch.setattr(alc, '_enabled', False)
    monkeypatch.setattr(alc, '_calls', 0)
    (tmp_path / 'data').mkdir()
    self.file = tmp_path / 'data' / 'AutoLaneChange'

  def calls(self, frames, left=False, right=False, v=FAST, brake=False, lat=True, result=False):
    cs = SimpleNamespace(leftBlinker=left, rightBlinker=right, vEgo=v, brakePressed=brake)
    return [alc.on_lane_change_confirm(result, cs, lat) for _ in range(frames)]

  def signal(self, **kw):
    assert not any(self.calls(n(5)))
    return [i for i, x in enumerate(self.calls(n(2), **{'left': True, **kw})) if x]

  def test_on_starts_with_an_explicit_true(self):
    self.file.write_text('1')
    self.calls(n(5))
    out = self.calls(n(2), left=True)
    assert out[TRIGGER] is True and sum(x is not False for x in out) == 1

  def test_inputs_reach_the_rules(self):
    self.file.write_text('1')
    assert self.signal(left=False, right=True) == [TRIGGER]
    for kw in ({'v': 49.9 / 3.6}, {'brake': True}, {'lat': False}, {'right': True}):
      assert self.signal(**kw) == [], kw

  @pytest.mark.parametrize('content', [None, '0', '', 'yes', 'True', '11', '\xff'])
  def test_anything_but_1_is_off(self, content):
    if content is not None:
      self.file.write_bytes(content.encode('latin-1'))
    assert self.signal() == []

  def test_another_plugins_result_is_kept(self):
    assert self.calls(5, result=True) == [True] * 5

  def test_toggle_is_picked_up_within_a_second_both_ways(self):
    assert self.signal() == []
    self.file.write_text('1')
    self.calls(20)
    assert self.signal() == [TRIGGER]
    self.file.write_text('0')
    self.calls(20)
    assert self.signal() == []

  def test_file_is_read_at_most_once_a_second(self, monkeypatch):
    reads = []
    monkeypatch.setattr(alc, '_read_enabled', lambda: bool(reads.append(1)))
    self.calls(200)
    assert len(reads) == 10

  def test_time_is_counted_while_the_toggle_is_off(self):
    """A signal before switching on still blocks the other side for 3 s."""
    self.calls(n(5))
    self.calls(n(0.65), right=True)
    self.file.write_text('1')
    self.calls(20)
    assert not any(self.calls(n(3), left=True))


class TestWiring:
  def test_manifest_entry_points_at_the_hook(self):
    with open(os.path.join(_PLUGIN_DIR, 'plugin.json')) as f:
      m = json.load(f)
    e = m['hooks']['desire.lane_change_confirm']
    assert e['module'] == 'auto_lane_change' and getattr(alc, e['function']) is alc.on_lane_change_confirm
    assert m['params']['AutoLaneChange']['default'] is False

  def test_module_imports_only_the_standard_library(self):
    """It runs in modeld: nothing from the UI, the car interface or openpilot may come in with it."""
    code = ("import sys; sys.path.insert(0, sys.argv[1]); before = set(sys.modules); import auto_lane_change; "
            "new = {m.split('.')[0] for m in set(sys.modules) - before} - {'auto_lane_change'}; "
            "print(sorted(new - set(sys.stdlib_module_names)))")
    out = subprocess.run([sys.executable, '-S', '-c', code, _PLUGIN_DIR], capture_output=True, text=True, check=True).stdout
    assert out.strip() == '[]'
