"""MAX with a curve: the daemon's real publish code feeding the real planner_hook.

The cap reaches the planner and the DCC setpoint as is, so it must fall in 1 km/h steps, never in
standard-speed steps (2026-12-23). Plan: docs/superpowers/plans/2026-12-23-smoother-curve-speed.md
"""
import importlib
import math
import os
import sys
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import pytest

_PLUGINS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
for _p in (_PLUGINS_DIR, os.path.dirname(_PLUGINS_DIR), os.path.join(_PLUGINS_DIR, 'speedlimitd')):
  if _p not in sys.path:
    sys.path.insert(0, _p)

KPH = 3.6
ROAD_MAX = {40: 46, 50: 58, 60: 69, 80: 88}


class Rig:
  """Daemon at 5 Hz -> its published dict -> planner_hook at 20 Hz, on one clock."""

  def __init__(self, sld, ph, monkeypatch, tmp_path, limit=60, label='OSM', set_kph=100.0, heartbeat=True):
    self.sld, self.ph, self.t, self.heartbeat = sld, ph, 1000.0, heartbeat
    self.monkeypatch = monkeypatch
    clock = NS(monotonic=lambda: self.t)
    monkeypatch.setattr(sld, 'time', clock)
    monkeypatch.setattr(ph, 'time', clock)
    monkeypatch.setattr(ph, '_get_sl_data', lambda: None)
    monkeypatch.setattr(ph, '_get_alive_data', lambda: None)
    self.telem = []
    monkeypatch.setattr(ph, '_publish', lambda tl: self.telem.append(dict(tl)))
    self.raw = 0
    monkeypatch.setattr(sld, 'curvature_speed_cap', lambda *a: self.raw)
    self.mw = mw = sld.SpeedLimitMiddleware()
    mw._sl_pub, mw._cmd_sub = MagicMock(), None
    mw._session_path = str(tmp_path / 'SessionMode')
    mw._params_last_read_t = 1e12
    self.cs = NS(vCruise=set_kph, vEgo=20.0, rightBlinker=False, leftBlinker=False)
    sm = MagicMock()
    sm.updated = {'modelV2': True, 'carState': True, 'deviceState': True}
    sm.__getitem__ = MagicMock(side_effect=lambda k: {'carState': self.cs, 'deviceState': NS(startedMonoTime=7)}.get(k, MagicMock()))
    mw.sm = sm
    self.set_limit(limit, label)
    self.gas, self.lead_kph = False, 0.0
    self.k = 0
    self.state = None

  def set_limit(self, limit, label):
    """The base inference the road limit is taken from (OSM: a trusted posted limit; VISION: the lane-count guess)."""
    mw = self.mw
    mw._osm_gate = (lambda now, gs: (True, '')) if label == 'OSM' else (lambda now, gs: (False, 'disabled'))
    mw.last_osm_speed_kph = float(limit)
    if label == 'VISION':
      self.monkeypatch.setattr(self.sld, 'lane_count_limit', lambda n: limit)
      mw.vision_cap_stable = 0

  def publish(self, raw=None):
    if raw is not None:
      self.raw = raw
    self.mw.update()
    self.state = self.mw._sl_pub.send.call_args[0][0]
    return self.state

  def hook(self, v_kph, v_cruise_kph=None):
    """One planner tick; the set speed is seeded at maxKph as the card hook does."""
    self.ph._sl_data, self.ph._sl_data_t = self.state, self.t
    self.ph._alive_data, self.ph._alive_t = ({'t': self.t}, self.t) if self.heartbeat else (None, None)
    sm = {'carState': NS(gasPressed=self.gas),
          'radarState': NS(leadOne=NS(present=self.lead_kph > 0, vLead=self.lead_kph / KPH))}
    vc = self.state['maxKph'] if v_cruise_kph is None else v_cruise_kph
    return self.ph.on_v_cruise(vc / KPH, v_kph / KPH, sm) * KPH

  def step(self, v_kph, raw=None, v_cruise_kph=None):
    if self.k % 4 == 0:
      self.publish(raw)
    out = self.hook(v_kph, v_cruise_kph)
    self.k += 1
    self.t += 0.05
    return out


@pytest.fixture
def rig(monkeypatch, tmp_path):
  for m in ('openpilot', 'openpilot.common', 'openpilot.common.realtime', 'openpilot.cereal', 'openpilot.cereal.messaging',
            'openpilot.common.swaglog', 'openpilot.common.params', 'openpilot.selfdrive', 'openpilot.selfdrive.plugins',
            'openpilot.selfdrive.plugins.plugin_bus'):
    monkeypatch.setitem(sys.modules, m, MagicMock())
  monkeypatch.setitem(sys.modules, 'openpilot.common.constants', MagicMock(CV=NS(KPH_TO_MS=1 / KPH, MS_TO_KPH=KPH)))
  import plugins.speedlimitd.planner_hook as ph
  import plugins.speedlimitd.speedlimitd as sld
  importlib.reload(sld)
  importlib.reload(ph)
  return lambda **kw: Rig(sld, ph, monkeypatch, tmp_path, **kw)


class TestSmoothCap:
  @pytest.mark.parametrize('heartbeat', [True, False])
  @pytest.mark.parametrize('label', ['OSM', 'VISION'])
  @pytest.mark.parametrize('limit', [40, 50, 60, 80])
  def test_a_smooth_cap_never_steps_the_output(self, rig, limit, label, heartbeat):
    """Car at MAX, cap falling 0.6 km/h per daemon update: no one-tick output drop above 1.0 km/h."""
    r = rig(limit=limit, label=label, heartbeat=heartbeat)
    v = ROAD_MAX[limit]
    outs, labels = [], []
    for k in range(560):
      cap = 0 if k < 40 else 99.0 - 0.15 * (k - 40)
      outs.append(r.step(v, raw=max(30, round(cap)) if cap else 0))
      labels.append(r.state['maxLabel'])
    drops = [a - b for a, b in zip(outs, outs[1:])]
    assert max(drops) <= 1.0 + 1e-6
    assert outs[0] == pytest.approx(v) and outs[-1] < 36.0         # it did bind, all the way down
    assert labels[0] == label and labels[-1] == 'CURVE'

  def test_the_release_ramp_reaches_the_planner_in_1_kph_steps(self, rig):
    r = rig(limit=60)
    outs = [r.step(45.0, raw=45 if k < 4 else 0) for k in range(300)]
    rises = [b - a for a, b in zip(outs, outs[1:])]
    assert outs[0] == pytest.approx(45.0) and outs[-1] == pytest.approx(69.0)
    assert max(rises) <= 1.0 + 1e-6 and min(rises) >= -1e-6


class TestMaxRuleWithACurve:
  def test_the_offset_stays_until_the_cap_is_below_it(self, rig):
    """Limit 60: MAX 69. Cap 69 is not CURVE, 68 is, and the car goes 69 -> 68, not 69 -> 60."""
    r = rig(limit=60)
    r.publish(69)
    assert (r.state['maxKph'], r.state['maxLabel'], r.state['safetyCapped']) == (69, 'OSM', False)
    assert r.state['safetyCap'] == 69
    assert r.hook(69) == pytest.approx(69.0)
    r.publish(68)
    assert (r.state['maxKph'], r.state['maxLabel'], r.state['safetyCapped'], r.state['safetyCap']) == (68, 'CURVE', True, 68)
    assert r.hook(69) == pytest.approx(68.0)

  @pytest.mark.parametrize('cap', [30, 37, 44, 57, 63, 68])
  def test_max_is_the_exact_cap_and_the_sign_fields_stay_snapped(self, rig, cap):
    r = rig(limit=60)
    p = r.publish(cap)
    assert p['maxKph'] == p['safetyCap'] == cap and isinstance(p['maxKph'], int) and isinstance(p['safetyCap'], int)
    assert p['curvatureCap'] == r.sld.snap_to_standard_speed(cap)
    assert p['speedLimit'] == min(60, r.sld.snap_to_standard_speed(cap))
    assert p['roadLimit'] == 60

  @pytest.mark.parametrize('cap,expected', [(52.4, 52), (52.5, 53), (53.5, 54)])
  def test_a_cap_between_two_numbers_rounds_half_up(self, rig, cap, expected):
    r = rig(limit=60)
    p = r.publish(cap)
    assert p['maxKph'] == p['safetyCap'] == expected

  def test_a_cap_rounding_up_to_the_road_max_is_not_a_curve(self, rig):
    r = rig(limit=60)
    p = r.publish(68.6)
    assert (p['maxKph'], p['maxLabel'], p['safetyCap'], p['safetyCapped']) == (69, 'OSM', 69, False)

  def test_manual_curve_below_the_set_speed(self, rig):
    r = rig(limit=80, set_kph=60.0)
    r.mw.confirmed = False
    p = r.publish(57)
    assert (p['mode'], p['maxKph'], p['maxLabel'], p['safetyCapped']) == ('manual', 57, 'CURVE', True)
    assert r.hook(60, v_cruise_kph=60) == pytest.approx(57.0)

  @pytest.mark.parametrize('cap', [60, 61, 75])
  def test_manual_curve_at_or_above_the_set_speed(self, rig, cap):
    r = rig(limit=40, set_kph=60.0)
    r.mw.confirmed = False
    p = r.publish(cap)
    assert (p['maxKph'], p['maxLabel'], p['safetyCapped'], p['safetyCap']) == (0, 'MANUAL', False, cap)
    assert r.hook(60, v_cruise_kph=60) == pytest.approx(60.0)

  def test_no_road_limit_the_curve_is_max(self, rig):
    r = rig(limit=60)
    r.mw._vision_hold = NS(update=lambda *a: (0, 'VISION'), last_release='', guard_remaining=0.0)
    p = r.publish(67)
    assert (p['maxKph'], p['maxLabel'], p['safetyCapped']) == (67, 'CURVE', True)

  def test_unresolved_session_has_no_max_and_is_not_capped(self, rig):
    r = rig(limit=60)
    r.mw.sm.updated['deviceState'] = False
    p = r.publish(45)
    assert (p['maxKph'], p['maxLabel'], p['safetyCapped'], p['safetyCap']) == (0, 'MANUAL', False, 45)
    assert r.hook(60, v_cruise_kph=60) == pytest.approx(60.0)       # as before: no MAX, no enforcement

  def test_toggle_off_publishes_nothing_about_curves(self, rig):
    r = rig(limit=60)
    r.mw.curve_speed_enabled = False
    p = r.publish(40)
    assert (p['maxKph'], p['maxLabel'], p['safetyCapped'], p['safetyCap'], p['curvatureCap'], p['curveCaps']) == (69, 'OSM', False, 0, 0, False)


class TestReactiveCap:
  def _pub(self, r, react_kph, curve=0):
    r.mw._update_reactive_cap = lambda *a: 0.0
    r.mw._react_cap_ms = react_kph / KPH
    return r.publish(curve)

  def test_alone(self, rig):
    p = self._pub(rig(limit=60), 52.3)
    assert (p['maxKph'], p['maxLabel'], p['safetyCap'], p['safetyCapped']) == (52, 'CURVE', 52, True)
    assert p['reactCap'] == pytest.approx(52.3)

  @pytest.mark.parametrize('react,curve,expected', [(44.0, 58, 44), (58.0, 44, 44)])
  def test_the_lower_of_the_two_wins(self, rig, react, curve, expected):
    r = rig(limit=60)
    p = self._pub(r, react, curve)
    assert p['maxKph'] == p['safetyCap'] == expected and p['maxLabel'] == 'CURVE'
    assert r.hook(69) == pytest.approx(expected)

  def test_above_the_road_max_it_only_bounds(self, rig):
    p = self._pub(rig(limit=40), 70.0)
    assert (p['maxKph'], p['maxLabel'], p['safetyCap'], p['safetyCapped']) == (46, 'OSM', 70, False)


class TestCapAlwaysBinds:
  def test_a_lead_override_is_bounded_by_the_cap(self, rig):
    """Guess 40 (MAX 46), curve cap 52, lead at 80: the override follows it to 52, not above."""
    r = rig(limit=40, label='VISION')
    r.lead_kph = 80.0
    outs = [r.step(46.0, raw=52) for _ in range(40)]
    assert r.state['maxLabel'] == 'VISION' and r.telem[-1]['state'] == 'lead_override'
    assert outs[-1] == pytest.approx(52.0) and max(outs) <= 52.0 + 1e-6

  def test_a_curve_max_ends_the_override_at_once(self, rig):
    r = rig(limit=40, label='VISION')
    r.lead_kph = 80.0
    for _ in range(40):
      r.step(46.0, raw=0)
    assert r.telem[-1]['state'] == 'lead_override'
    r.k = 0
    assert r.step(60.0, raw=44) == pytest.approx(44.0)

  @pytest.mark.parametrize('cap', [40, 47, 55])
  def test_the_output_guard_never_holds_above_the_cap(self, rig, cap):
    """Raised output (set speed below MAX), then the heartbeat is lost as the curve appears."""
    r = rig(limit=60)
    for _ in range(20):
      r.step(69.0, raw=0, v_cruise_kph=50)
    assert r.telem[-1]['vCruiseOut'] == pytest.approx(69.0)
    r.heartbeat, r.k = False, 0
    outs = [r.step(69.0, raw=cap, v_cruise_kph=50) for _ in range(40)]
    assert max(outs) <= cap + 1e-6

  def test_the_hook_never_exceeds_the_published_cap(self, rig):
    """A noisy cap crossing the road MAX, with the car below and above it."""
    r = rig(limit=60)
    for k in range(600):
      raw = int(round(62 + 14 * math.sin(k / 37.0) + 5 * math.sin(k / 5.0)))
      out = r.step(50 + 25 * math.sin(k / 90.0), raw=raw)
      assert out <= r.state['safetyCap'] + 1e-6


class TestNonFiniteCaps:
  @pytest.mark.parametrize('bad', [float('nan'), float('inf')])
  @pytest.mark.parametrize('which', ['curve', 'react', 'both'])
  def test_a_non_finite_cap_is_never_published(self, rig, bad, which):
    r = rig(limit=60)
    r.mw._update_reactive_cap = lambda *a: 0.0
    r.mw.sm.updated['modelV2'] = False
    if which in ('curve', 'both'):
      r.mw.curvature_cap = bad
    if which in ('react', 'both'):
      r.mw._react_cap_ms = bad
    p = r.publish()
    assert all(math.isfinite(v) for v in p.values() if isinstance(v, float))
    assert (p['maxKph'], p['maxLabel'], p['safetyCap'], p['curvatureCap'], p['speedLimit'], p['safetyCapped']) == (69, 'OSM', 0, 0, 60, False)

  def test_a_finite_cap_still_counts_next_to_a_non_finite_one(self, rig):
    r = rig(limit=60)
    r.mw._update_reactive_cap = lambda *a: 0.0
    r.mw._react_cap_ms = float('nan')
    assert r.publish(50)['maxKph'] == 50

  @pytest.mark.parametrize('bad', [float('nan'), float('inf')])
  def test_a_non_finite_measured_speed_does_not_poison_the_reactive_cap(self, rig, bad):
    r = rig(limit=60)
    lp = MagicMock()
    lp.velocityDevice.x, lp.angularVelocityDevice.z = 20.0, 0.175           # 3.5 m/s2
    base = r.mw.sm.__getitem__.side_effect
    r.mw.sm.__getitem__ = MagicMock(side_effect=lambda k: lp if k == 'deviceMotion' else base(k))
    r.mw.sm.updated['deviceMotion'] = True
    for k in range(20):
      lp.velocityDevice.x = bad if k in (6, 7, 8) else 20.0
      p = r.publish(0)
      r.t += 0.2
      assert math.isfinite(p['reactCap'])
    assert p['reactCapEngaged'] is True and p['maxLabel'] == 'CURVE'
