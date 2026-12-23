"""Tests for planner_hook — the jerk-limited allowed-speed ceiling and the MAX-block targeting.

Specs: docs/superpowers/specs/2026-09-10-speedlimitd-jerk-limited-ceiling-design.md,
       docs/superpowers/specs/2026-12-17-speedlimitd-max-block-design.md
"""
import os
import sys
import importlib
import pytest
from unittest.mock import MagicMock
from types import SimpleNamespace

_PLUGINS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
if _PLUGINS_DIR not in sys.path:
  sys.path.insert(0, _PLUGINS_DIR)
_REPO_ROOT = os.path.dirname(_PLUGINS_DIR)
if _REPO_ROOT not in sys.path:
  sys.path.insert(0, _REPO_ROOT)


@pytest.fixture
def ph(monkeypatch):
  """planner_hook with openpilot's CV stubbed, module state cleared."""
  mock_cv = MagicMock()
  mock_cv.KPH_TO_MS = 1.0 / 3.6
  mock_cv.MS_TO_KPH = 3.6
  # monkeypatch, not plain assignment: a leaked stub would hide the real openpilot.common
  # from every later test in the session (the planner integration tests need it)
  monkeypatch.setitem(sys.modules, 'openpilot.common', MagicMock())
  monkeypatch.setitem(sys.modules, 'openpilot.common.constants', MagicMock(CV=mock_cv))

  import plugins.speedlimitd.planner_hook as mod
  importlib.reload(mod)
  mod._sl_sub = None
  mod._sl_data = None
  mod._sl_data_t = None
  mod._alive_sub = None
  mod._alive_data = None
  mod._alive_t = None
  mod._ceiling_ms = None
  mod._ceiling_rate = 0.0
  mod._last_t = None
  # Tests set _sl_data directly and tick for simulated seconds, while the real daemon
  # re-publishes at 5 Hz: the shim stamps the state (and, when mod._heartbeat_on, the card
  # hook's heartbeat) as freshly received on every tick. mod._refresh = False freezes both,
  # for the staleness tests. The default is the lower-only path: no heartbeat.
  mod._orig_get_sl_data = mod._get_sl_data
  mod._heartbeat_on = False
  mod._refresh = True

  def _shim():
    n = mod.time.monotonic()
    if mod._refresh:
      if mod._sl_data is not None:
        mod._sl_data_t = n
      if mod._heartbeat_on:
        mod._alive_data, mod._alive_t = {'t': n}, n
  mod._get_sl_data = _shim
  mod._get_alive_data = lambda: None
  return mod


def mk_state(limit, source=2, safety=False, confirmed=True, road='A', cap=0, label=None):
  """A speedLimitState payload as the daemon publishes it. The MAX fields come from
  max_rule.compute_max, so the fixtures carry the daemon's own semantics: `limit` is the
  road limit (or, with safety/source 4, the curve cap), `cap` the safetyCap (None = an
  older daemon without the field), `label` the road label (default VISION)."""
  from plugins.speedlimitd.max_rule import compute_max
  d = {'confirmed': confirmed, 'speedLimit': limit, 'safetyCapped': safety, 'source': source,
       'roadName': road, 'wayRef': ''}
  if cap is not None:
    d['safetyCap'] = cap
  if not confirmed:
    mx, lab = 0, 'MANUAL'
  elif safety or source == 4:
    mx, lab = (int(limit), 'CURVE') if limit > 0 else (0, 'MANUAL')
  else:
    mx, lab = compute_max('speedlimitd', limit, label or 'VISION', cap or 0, 0)
  d.update(mode='speedlimitd' if confirmed else 'manual', maxKph=mx, maxLabel=lab,
           roadLimit=limit, roadLabel=label or 'VISION', maxSeq=0)
  return d


DT = 0.05  # plannerd runs on modelV2 — DT_MDL


def _trace(ph, start_kph, target_kph, dt=DT, max_s=120.0):
  """Advance the ceiling to the target, returning [(t, ceiling_ms, rate_ms2)]."""
  ceiling = start_kph / 3.6
  target = target_kph / 3.6
  rate = 0.0
  out = [(0.0, ceiling, rate)]
  t = 0.0
  while t < max_s:
    ceiling, rate = ph._advance_ceiling(ceiling, rate, target, dt)
    t += dt
    out.append((t, ceiling, rate))
    if ceiling == target and rate == 0.0:
      break
  return out


class TestAdvanceCeiling:
  def test_jerk_bound_on_descent(self, ph):
    """No tick may change the rate by more than J_DOWN * dt. This is the point
    of the whole design: DCC reacts to setpoint gap, so the slope must be
    continuous, not just the value."""
    tr = _trace(ph, 88.0, 46.0)
    for (_, _, r0), (_, _, r1) in zip(tr, tr[1:]):
      assert abs(r1 - r0) <= ph.CEIL_J_DOWN * DT + 1e-9

  def test_value_continuity_on_descent(self, ph):
    """No tick may change the ceiling by more than A_DOWN * dt."""
    tr = _trace(ph, 88.0, 46.0)
    for (_, c0, _), (_, c1, _) in zip(tr, tr[1:]):
      assert abs(c1 - c0) <= ph.CEIL_A_DOWN * DT + 1e-9

  def test_descent_is_monotonic_and_does_not_overshoot(self, ph):
    tr = _trace(ph, 88.0, 46.0)
    target = 46.0 / 3.6
    for (_, c0, _), (_, c1, _) in zip(tr, tr[1:]):
      assert c1 <= c0 + 1e-9, 'ceiling rose during a descent'
    for _, c, _ in tr:
      assert c >= target - 1e-9, 'ceiling undershot the target'

  def test_arrives_with_zero_slope(self, ph):
    tr = _trace(ph, 88.0, 46.0)
    _, c_end, r_end = tr[-1]
    assert c_end == pytest.approx(46.0 / 3.6, abs=1e-9)
    assert r_end == 0.0

  def test_peak_descent_rate_respects_a_down(self, ph):
    tr = _trace(ph, 88.0, 46.0)
    assert min(r for _, _, r in tr) >= -ph.CEIL_A_DOWN - 1e-9

  def test_80_to_40_lands_in_the_expected_window(self, ph):
    """Spec: ~24 s. Ramp-in 1.0 s + 11.1/0.5 hold + ramp-out 1.0 s."""
    tr = _trace(ph, 88.0, 46.0)
    assert 22.0 <= tr[-1][0] <= 27.0

  def test_rising_limit_is_applied_immediately(self, ph):
    """A rising limit is a release, not a manoeuvre. The hook only ever lowers
    v_cruise, so raising the ceiling merely stops capping — DCC's own
    acceleration envelope shapes what follows. Ramping it only delayed it."""
    c, r = ph._advance_ceiling(46.0 / 3.6, 0.0, 88.0 / 3.6, DT)
    assert c == pytest.approx(88.0 / 3.6, abs=1e-9)
    assert r == 0.0

  def test_rising_limit_is_immediate_even_from_a_standstill_ceiling(self, ph):
    c, r = ph._advance_ceiling(30.0 / 3.6, 0.0, 120.0 / 3.6, DT)
    assert c == pytest.approx(120.0 / 3.6, abs=1e-9)
    assert r == 0.0

  def test_retarget_mid_ramp_stays_continuous(self, ph):
    """80 -> 60, then 40 arrives while still ramping. No step in value or slope."""
    target_a = 69.0 / 3.6
    target_b = 46.0 / 3.6
    ceiling, rate = 88.0 / 3.6, 0.0
    prev = (ceiling, rate)
    for i in range(1200):
      target = target_a if i < 40 else target_b
      ceiling, rate = ph._advance_ceiling(ceiling, rate, target, DT)
      assert abs(rate - prev[1]) <= ph.CEIL_J_DOWN * DT + 1e-9
      assert abs(ceiling - prev[0]) <= ph.CEIL_A_DOWN * DT + 1e-9
      prev = (ceiling, rate)
    assert ceiling == pytest.approx(target_b, abs=1e-9)
    assert rate == 0.0

  def test_reversal_mid_descent_releases_at_once(self, ph):
    """The limit rises while the ceiling is still falling. The release wins
    immediately and the descent slope is dropped with it."""
    ceiling, rate = 88.0 / 3.6, 0.0
    for _ in range(40):
      ceiling, rate = ph._advance_ceiling(ceiling, rate, 46.0 / 3.6, DT)
    assert rate < 0.0, 'precondition: still descending'
    ceiling, rate = ph._advance_ceiling(ceiling, rate, 100.0 / 3.6, DT)
    assert ceiling == pytest.approx(100.0 / 3.6, abs=1e-9)
    assert rate == 0.0

  def test_already_at_target_is_a_no_op(self, ph):
    target = 46.0 / 3.6
    assert ph._advance_ceiling(target, 0.0, target, DT) == (target, 0.0)

  def test_zero_dt_does_not_move_the_ceiling(self, ph):
    c, r = ph._advance_ceiling(88.0 / 3.6, 0.0, 46.0 / 3.6, 0.0)
    assert c == pytest.approx(88.0 / 3.6)
    assert r == 0.0


class TestCeilingInOnVCruise:
  """The ceiling as on_v_cruise actually drives it, with a fake clock."""

  def _sm(self, gas=False, lead_present=False, lead_vLead=0.0, right=False, left=False):
    cs = MagicMock()
    cs.gasPressed = gas
    cs.rightBlinker = right
    cs.leftBlinker = left
    # Shaped like 0.11.2's RadarState.LeadData: `present` (renamed from
    # `status`, upstream #38339). A strict object, so reading a field the
    # schema does not have raises as capnp does on the car.
    lead = SimpleNamespace(present=lead_present, vLead=lead_vLead)
    radar = MagicMock()
    radar.leadOne = lead
    sm = MagicMock()

    def getitem(key):
      if key == 'carState':
        return cs
      if key == 'radarState':
        return radar
      return MagicMock()

    sm.__getitem__ = MagicMock(side_effect=getitem)
    return sm

  def _sl(self, ph, speed_limit, source=1, safety=False, confirmed=True, road='A', label=None):
    ph._sl_data = mk_state(speed_limit, source, safety, confirmed, road, cap=0, label=label)

  def _clock(self, ph, monkeypatch, t0=1000.0):
    """Fake monotonic clock. `clk['t'] += DT` advances one planner tick."""
    clk = {'t': t0}
    monkeypatch.setattr(ph.time, 'monotonic', lambda: clk['t'])
    return clk

  # --- first reading is immediate, not ramped -------------------------

  def test_first_reading_applies_immediately(self, ph, monkeypatch):
    """No ramp from a null ceiling — there is nothing to ramp from."""
    self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    assert ph.on_v_cruise(100 / 3.6, 25.0, self._sm()) == pytest.approx(88 / 3.6, abs=0.01)

  # --- a drop ramps ---------------------------------------------------

  def test_drop_does_not_jump(self, ph, monkeypatch):
    """80 -> 40 must not land on 46 km/h the very next tick."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    out = ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    assert out > 80 / 3.6, 'ceiling teleported to the new limit'

  def test_drop_reaches_the_target(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=1)
    out = None
    for _ in range(600):
      clk['t'] += DT
      out = ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    assert out == pytest.approx(46 / 3.6, abs=0.01)

  def test_drop_is_monotonic_and_never_speeds_up(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    prev = ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=1)
    for _ in range(600):
      clk['t'] += DT
      out = ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
      assert out <= prev + 1e-9
      assert out <= 100 / 3.6 + 1e-9, 'returned above the incoming v_cruise'
      prev = out

  # --- safety caps bypass the ramp ------------------------------------

  def test_safety_cap_bypasses_the_ramp(self, ph, monkeypatch):
    """A tightening curve must bite now, not in 16 s."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=4, safety=True)
    clk['t'] += DT
    # safetyCapped => no offset, exact limit, immediately
    assert ph.on_v_cruise(100 / 3.6, 25.0, self._sm()) == pytest.approx(40 / 3.6, abs=0.01)

  def test_safety_cap_release_is_immediate(self, ph, monkeypatch):
    """Curve ends, limit goes back up: the cap lifts on the next tick rather
    than holding the car down while a ramp catches up."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=4, safety=True)
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 80, source=1)
    clk['t'] += DT
    out = ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    assert out == pytest.approx(88 / 3.6, abs=0.01)

  # --- gas -------------------------------------------------------------

  def test_ceiling_keeps_ramping_while_gas_is_pressed(self, ph, monkeypatch):
    """The ceiling is a function of the limit, not of the driver. On release
    the limit must already be where it belongs, not 16 s behind."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=1)
    for _ in range(600):
      clk['t'] += DT
      ph.on_v_cruise(100 / 3.6, 25.0, self._sm(gas=True))
    assert ph._ceiling_ms == pytest.approx(46 / 3.6, abs=0.01)

  # --- reset -----------------------------------------------------------

  def test_invalid_limit_clears_the_ceiling(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 0, source=1)                       # no limit (maxKph 0)
    clk['t'] += DT
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    assert ph._ceiling_ms is None
    # …and the next valid limit is applied immediately, not ramped from stale state
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    assert ph.on_v_cruise(100 / 3.6, 25.0, self._sm()) == pytest.approx(46 / 3.6, abs=0.01)

  def test_road_change_does_not_reset_the_ceiling(self, ph, monkeypatch):
    """Resetting on a road change would reintroduce exactly the jump we removed."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1, road='A')
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=1, road='B')
    clk['t'] += DT
    out = ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    assert out > 80 / 3.6, 'ceiling was reset by the road change'

  # --- dt hygiene -------------------------------------------------------

  def test_long_stall_does_not_lurch(self, ph, monkeypatch):
    """A 10 s gap between ticks (process stall) must be clamped to CEIL_DT_MAX,
    not integrated as a 10 s step."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=1)
    clk['t'] += 10.0
    out = ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    assert out > 87 / 3.6, 'a stalled tick integrated the whole gap'


class TestDescentAnchor:
  """A fresh drop anchors the ceiling to current speed.

  The ceiling used to begin every descent at the OLD limit + offset, even when
  the car was already far below it — on 80 -> 40 at 55 km/h that is ~20 s
  (~300 m) of dead air before the cap reaches the car and anything happens.
  Anchoring is a step in the CAP, not in the setpoint GAP: clamping 88 -> 55
  while the car is doing 55 leaves zero error, so there is nothing for DCC to
  react to. modelV2/MPC decides vTarget; the ceiling only bounds it.
  """
  _sm = TestCeilingInOnVCruise._sm
  _sl = TestCeilingInOnVCruise._sl
  _clock = TestCeilingInOnVCruise._clock

  def test_drop_anchors_ceiling_to_current_speed(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    v = 55 / 3.6
    self._sl(ph, 80, source=1)
    assert ph.on_v_cruise(120 / 3.6, v, self._sm()) == pytest.approx(88 / 3.6, abs=0.01)
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    out = ph.on_v_cruise(120 / 3.6, v, self._sm())
    assert out == pytest.approx(v, abs=0.05), 'ceiling did not anchor to v_ego'

  def test_anchor_makes_the_cap_bite_at_once(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    v = 55 / 3.6
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    assert ph.on_v_cruise(120 / 3.6, v, self._sm()) <= v + 1e-9

  def test_anchor_never_goes_below_the_new_target(self, ph, monkeypatch):
    """Driver already slower than the new limit: the cap must not be dragged
    down to their speed and hold them there."""
    clk = self._clock(ph, monkeypatch)
    v = 30 / 3.6
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    assert ph._ceiling_ms == pytest.approx(46 / 3.6, abs=0.01)

  def test_anchor_never_raises_the_ceiling(self, ph, monkeypatch):
    """Driver above the old limit: anchoring must not hand them a higher cap."""
    clk = self._clock(ph, monkeypatch)
    v = 95 / 3.6
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    assert ph._ceiling_ms == pytest.approx(88 / 3.6, abs=0.05)

  def test_ramp_still_governs_after_the_anchor(self, ph, monkeypatch):
    """Anchoring sets where the descent starts; CEIL_A_DOWN still sets how fast."""
    clk = self._clock(ph, monkeypatch)
    v = 55 / 3.6
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    self._sl(ph, 40, source=1)
    prev = None
    for _ in range(900):
      clk['t'] += DT
      out = ph.on_v_cruise(120 / 3.6, v, self._sm())
      if prev is not None:
        assert out <= prev + 1e-9
        assert abs(out - prev) <= ph.CEIL_A_DOWN * DT + 1e-9, 'anchored ramp broke the rate limit'
      prev = out
    assert prev == pytest.approx(46 / 3.6, abs=0.01)

  def test_anchor_only_fires_on_a_fresh_drop(self, ph, monkeypatch):
    """Mid-ramp ticks must not keep re-anchoring to a decelerating v_ego —
    that would ratchet the cap down with the car."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(120 / 3.6, 55 / 3.6, self._sm())
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    ph.on_v_cruise(120 / 3.6, 55 / 3.6, self._sm())
    for _ in range(20):
      clk['t'] += DT
      ph.on_v_cruise(120 / 3.6, 20 / 3.6, self._sm())   # car brakes hard on its own
    assert ph._ceiling_ms > 46 / 3.6, 'ceiling ratcheted down with v_ego'


class TestEnforcementTelemetry:
  """The payload published to /tmp/plugin_bus/speedLimitEnforce.

  bus_logger auto-discovers topics, so these dicts land in pluginBusLog in the
  rlog. Without them a drive can only be analysed by inferring the cap from
  longitudinalPlan.aTarget — the MPC output, with lead-following mixed in.
  """
  _sm = TestCeilingInOnVCruise._sm
  _sl = TestCeilingInOnVCruise._sl
  _clock = TestCeilingInOnVCruise._clock

  @pytest.fixture
  def bus(self, ph, monkeypatch):
    """Capture published telemetry instead of binding a real socket."""
    sent = []
    ph._pub = type("P", (), {"send": staticmethod(lambda d: sent.append(dict(d)))})()
    ph._pub_ok = True
    return sent

  def test_publishes_every_tick_on_every_path(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    ph._sl_data = None
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())          # no_data
    self._sl(ph, 80, source=1, confirmed=False)
    clk['t'] += DT; ph.on_v_cruise(100 / 3.6, 25.0, self._sm())   # manual
    self._sl(ph, 80, source=1)
    clk['t'] += DT; ph.on_v_cruise(100 / 3.6, 25.0, self._sm())   # capped
    clk['t'] += DT; ph.on_v_cruise(100 / 3.6, 25.0, self._sm(gas=True))  # gas
    states = [m['state'] for m in bus]
    assert states == ['no_data', 'manual', 'capped', 'gas']
    assert len(bus) == 4, 'one sample per tick, no gaps in the series'

  def test_capped_sample_carries_the_ceiling_and_the_cap(self, ph, bus, monkeypatch):
    self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    out = ph.on_v_cruise(100 / 3.6, 20.0, self._sm())
    m = bus[-1]
    assert m['state'] == 'capped'
    assert m['capActive'] is True
    assert m['limit'] == 80
    assert m['target'] == pytest.approx(88.0, abs=0.05)
    assert m['ceiling'] == pytest.approx(88.0, abs=0.05)
    assert m['vCruiseOut'] == pytest.approx(out * 3.6, abs=0.05)
    assert m['vCruiseIn'] == pytest.approx(100.0, abs=0.05)
    assert m['vEgo'] == pytest.approx(72.0, abs=0.05)

  def test_not_binding_is_distinguishable_from_capped(self, ph, bus, monkeypatch):
    self._clock(ph, monkeypatch)
    self._sl(ph, 120, source=1)
    ph.on_v_cruise(40 / 3.6, 11.0, self._sm())
    assert bus[-1]['state'] == 'not_binding'
    assert bus[-1]['capActive'] is False

  def test_anchor_event_is_recorded_with_from_and_to(self, ph, bus, monkeypatch):
    """The anchor is a one-tick event — if it is not logged it is invisible."""
    clk = self._clock(ph, monkeypatch)
    v = 55 / 3.6
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    assert bus[-1]['anchored'] is False
    self._sl(ph, 40, source=1)
    clk['t'] += DT
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    m = bus[-1]
    assert m['anchored'] is True
    assert m['anchorFrom'] == pytest.approx(88.0, abs=0.1)
    assert m['anchorTo'] == pytest.approx(55.0, abs=0.1)
    clk['t'] += DT
    ph.on_v_cruise(120 / 3.6, v, self._sm())
    assert bus[-1]['anchored'] is False, 'anchor flag must not stick across ticks'

  def test_ceiling_rate_is_published_so_jerk_is_measurable(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    ph.on_v_cruise(120 / 3.6, 25.0, self._sm())
    self._sl(ph, 40, source=1)
    for _ in range(60):
      clk['t'] += DT
      ph.on_v_cruise(120 / 3.6, 25.0, self._sm())
    rates = [m['ceilingRate'] for m in bus if m['state'] == 'capped']
    assert min(rates) < -0.3, 'descent slope never showed up in telemetry'
    for a, b in zip(rates, rates[1:]):
      assert abs(b - a) <= ph.CEIL_J_DOWN * DT + 1e-6

  def test_max_fields_are_visible_and_the_floors_are_gone(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=2, label='OSM')
    ph.on_v_cruise(100 / 3.6, 25.0, self._sm())
    m = bus[-1]
    assert (m['maxKph'], m['maxLabel'], m['mode'], m['raiseAllowed']) == (88, 'OSM', 'speedlimitd', False)
    ph._heartbeat_on = True
    clk['t'] += DT
    ph.on_v_cruise(60 / 3.6, 25.0, self._sm())
    assert bus[-1]['raiseAllowed'] is True and bus[-1]['state'] == 'raised'
    # the baseline / gas floors and the exit-intent release are retired
    assert not {'baselineFloor', 'gasFloor', 'exitRelease'} & set(bus[-1])

  def test_lead_override_is_visible(self, ph, bus, monkeypatch):
    """The override engages after the 0.5 s entry debounce, not on the first tick."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    sm = self._sm(lead_present=True, lead_vLead=100 / 3.6)
    ph.on_v_cruise(100 / 3.6, 25.0, sm)
    assert bus[-1]['state'] == 'capped'
    for _ in range(10):
      clk['t'] += DT
      ph.on_v_cruise(100 / 3.6, 25.0, sm)
    assert bus[-1]['state'] == 'lead_override'
    assert bus[-1]['capActive'] is False

  def test_a_broken_bus_never_reaches_the_planner(self, ph, monkeypatch):
    """Telemetry is best-effort. A publish failure must not change the cap."""
    self._clock(ph, monkeypatch)
    def boom(_): raise RuntimeError('bus gone')
    ph._pub = type("P", (), {"send": staticmethod(boom)})()
    ph._pub_ok = True
    self._sl(ph, 80, source=1)
    assert ph.on_v_cruise(100 / 3.6, 20.0, self._sm()) == pytest.approx(88 / 3.6, abs=0.01)


class TestAnchorsWithoutFloors:
  """The baseline floor and the gas floor are retired (MAX block, 2026-12-17). Where a
  floor used to hold the output at v_ego, the ceiling now anchors at v_ego once and
  descends to MAX at CEIL_A_DOWN: after a gas release, and on a manual -> speedlimitd
  switch above MAX. Neither steps the output down.
  """
  _sm = TestCeilingInOnVCruise._sm
  _sl = TestCeilingInOnVCruise._sl
  _clock = TestCeilingInOnVCruise._clock

  def _tick(self, ph, clk, v_cruise_kph, v_kph, sm=None, n=1):
    out = None
    for _ in range(n):
      clk['t'] += DT
      out = ph.on_v_cruise(v_cruise_kph / 3.6, v_kph / 3.6, sm or self._sm())
    return out

  @pytest.mark.parametrize('heartbeat', [False, True])
  def test_gas_release_above_max_does_not_step_the_output_down(self, ph, monkeypatch, heartbeat):
    ph._heartbeat_on = heartbeat
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2)                          # MAX 46
    self._tick(ph, clk, 100, 68)
    self._tick(ph, clk, 100, 68, sm=self._sm(gas=True), n=int(7.0 / DT))
    out = self._tick(ph, clk, 100, 68)
    assert 68 / 3.6 - out <= ph.CEIL_A_DOWN * DT + 1e-9, 'output stepped down on the gas release'
    prev = out
    for _ in range(100):
      out = self._tick(ph, clk, 100, 68)
      assert out <= prev + 1e-9 and prev - out <= ph.CEIL_A_DOWN * DT + 1e-9
      prev = out
    assert prev < 68 / 3.6 - 0.5 and prev > 46 / 3.6

  def test_gas_release_descends_all_the_way_to_max(self, ph, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2)
    self._tick(ph, clk, 100, 68, sm=self._sm(gas=True), n=10)
    out = self._tick(ph, clk, 100, 68, n=int(60.0 / DT))
    assert out == pytest.approx(46 / 3.6, abs=1e-6)

  def test_gas_release_below_max_does_not_anchor(self, ph, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2)
    self._tick(ph, clk, 100, 30, sm=self._sm(gas=True), n=10)
    self._tick(ph, clk, 100, 30)
    assert ph._ceiling_ms == pytest.approx(46 / 3.6, abs=1e-9)

  def test_gas_release_under_a_curve_cap_is_exact_at_once(self, ph, monkeypatch):
    """A curve cap is assigned directly: the gas release never re-anchors above it."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 50, source=4, safety=True)
    self._tick(ph, clk, 100, 62.8, sm=self._sm(gas=True), n=5)
    out = self._tick(ph, clk, 100, 62.8)
    assert out == pytest.approx(50 / 3.6, abs=1e-6)

  def test_the_anchor_is_one_event_in_the_telemetry(self, ph, monkeypatch):
    sent = []
    ph._pub = type("P", (), {"send": staticmethod(lambda d: sent.append(dict(d)))})()
    ph._pub_ok = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2)
    self._tick(ph, clk, 100, 68, sm=self._sm(gas=True), n=5)
    self._tick(ph, clk, 100, 68)
    m = sent[-1]
    assert m['anchored'] is True and m['anchorTo'] == pytest.approx(68.0, abs=0.1)
    self._tick(ph, clk, 100, 68)
    assert sent[-1]['anchored'] is False

  @pytest.mark.parametrize('heartbeat', [False, True])
  def test_manual_to_speedlimitd_above_max_anchors(self, ph, monkeypatch, heartbeat):
    ph._heartbeat_on = heartbeat
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, confirmed=False)         # manual at 90 km/h
    self._tick(ph, clk, 100, 90, n=5)
    assert ph._ceiling_ms is None
    self._sl(ph, 40, source=2)                          # tap: speedlimitd, MAX 46
    out = self._tick(ph, clk, 46, 90)                   # the card hook re-seeded the set speed at MAX
    assert ph._ceiling_ms == pytest.approx(90 / 3.6, abs=1e-6)
    if heartbeat:
      assert out == pytest.approx(90 / 3.6, abs=1e-6), 'no one-step drop'
    prev = out
    for _ in range(40):
      out = self._tick(ph, clk, 46, 90)
      assert prev - out <= ph.CEIL_A_DOWN * DT + 1e-9
      prev = out

  def test_manual_to_speedlimitd_below_max_does_not_anchor(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, confirmed=False)
    self._tick(ph, clk, 100, 30, n=3)
    self._sl(ph, 40, source=2)
    self._tick(ph, clk, 100, 30)
    assert ph._ceiling_ms == pytest.approx(46 / 3.6, abs=1e-9)

  def test_a_fresh_start_above_max_is_not_anchored(self, ph, monkeypatch):
    """Only a manual -> speedlimitd switch anchors; the first reading of a session is immediate."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2)
    self._tick(ph, clk, 100, 90)
    assert ph._ceiling_ms == pytest.approx(46 / 3.6, abs=1e-9)


class TestLeadOverrideDebounced:
  """A faster lead overrides ANY non-safety confirmed limit (guessed ones too),
  with a 0.5 s entry debounce and a 1.0 s release hold. Route 538, 2026-11-12:
  a guessed 40 pulled the car 83 -> 50 km/h behind a lead that ran 50-63.
  Spec: scratchpad plan_sl_inferred_lead.md (rev 3).
  """
  _sm = TestCeilingInOnVCruise._sm
  _clock = TestCeilingInOnVCruise._clock

  @pytest.fixture
  def bus(self, ph):
    sent = []
    ph._pub = type("P", (), {"send": staticmethod(lambda d: sent.append(dict(d)))})()
    ph._pub_ok = True
    return sent

  def _sl(self, ph, limit, source=2, safety=False, confirmed=True, road='A', cap=0, label=None):
    """cap=None omits the field (an older daemon)."""
    ph._sl_data = mk_state(limit, source, safety, confirmed, road, cap, label)

  def _lead(self, kph):
    return self._sm(lead_present=True, lead_vLead=kph / 3.6)

  def _run(self, ph, clk, n, v_ego_kph, sm, v_cruise_kph=101.0):
    outs = []
    for _ in range(n):
      clk['t'] += DT
      outs.append(ph.on_v_cruise(v_cruise_kph / 3.6, v_ego_kph / 3.6, sm))
    return outs

  def _states(self, bus, n):
    return [m['state'] for m in bus[-n:]]

  # (a) / (b)
  @pytest.mark.parametrize('road', ['A', ''])
  def test_inferred_override_after_half_a_second_not_before(self, ph, bus, monkeypatch, road):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road=road)
    sm = self._lead(63)
    self._run(ph, clk, 1, 70.0, sm)
    outs = self._run(ph, clk, 8, 70.0, sm)           # t = 0.05 .. 0.40 s
    assert set(self._states(bus, 9)) == {'capped'}
    assert all(o < 101 / 3.6 for o in outs)
    out = self._run(ph, clk, 3, 70.0, sm)            # crosses 0.5 s
    assert self._states(bus, 3)[-1] == 'lead_override'
    assert out[-1] == pytest.approx(63 / 3.6)       # decision C: the lead's speed, not the set speed

  # (c)
  def test_inferred_slow_lead_stays_capped(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    outs = self._run(ph, clk, 60, 70.0, self._lead(42))   # target 46, entry needs lead > 46*1.05 = 48.3; 42 never qualifies
    assert set(self._states(bus, 60)) == {'capped'}
    assert outs[-1] == pytest.approx(46 / 3.6, abs=0.01)

  # (d)
  def test_one_tick_spike_never_overrides(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 20, 70.0, self._sm())
    self._run(ph, clk, 1, 70.0, self._lead(63))
    self._run(ph, clk, 20, 70.0, self._sm())
    assert 'lead_override' not in self._states(bus, 41)
    assert 'lead_hold' not in self._states(bus, 41)

  def test_flicker_never_accumulates(self, ph, bus, monkeypatch):
    """0.4 s on, one tick off, 0.4 s on: the debounce restarts, never engages."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    for _ in range(3):
      self._run(ph, clk, 8, 70.0, self._lead(63))
      self._run(ph, clk, 1, 70.0, self._sm())
    assert 'lead_override' not in [m['state'] for m in bus]

  # (e) / (f)
  @pytest.mark.parametrize('source,road', [(2, 'A'), (2, ''), (1, 'A')])
  def test_release_is_anchored_at_the_override_output(self, ph, bus, monkeypatch, source, road):
    """Decision C: the override outputs the lead's speed (70) while the car (80) is
    faster; the release re-anchors the ceiling at that output, so nothing steps."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 60, source=source, road=road)
    self._run(ph, clk, 10, 80.0, self._sm())
    self._sl(ph, 40, source=source, road=road)        # 60 -> 40 under the override
    self._run(ph, clk, 60, 80.0, self._lead(70))
    assert bus[-1]['state'] == 'lead_override'
    # lead gone; hold 1.0 s then release
    outs = self._run(ph, clk, 40, 80.0, self._sm())
    states = self._states(bus, 40)
    rel = next(i for i, st in enumerate(states) if st not in ('lead_hold', 'lead_override'))
    assert all(st == 'lead_hold' for st in states[:rel])
    assert outs[rel] * 3.6 >= 70.0 - 0.1, 'release tick must not step below the override output'
    flags = [m['anchored'] for m in bus[-40:]]
    assert flags[rel] is True and flags.count(True) == 1
    m = bus[-40 + rel]
    assert m['anchorTo'] == pytest.approx(70.0, abs=0.1)
    for a, b in zip(outs[rel:], outs[rel + 1:]):
      assert b - a >= -ph.CEIL_A_DOWN * DT - 1e-6, 'descent faster than CEIL_A_DOWN'

  # (g)
  def test_release_below_target_leaves_the_ceiling(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 60, 30.0, self._lead(60))
    assert bus[-1]['state'] == 'lead_override'
    self._run(ph, clk, 40, 30.0, self._sm())
    states = self._states(bus, 40)
    rel = next(i for i, st in enumerate(states) if st != 'lead_hold')
    m = bus[-40 + rel]
    assert m['state'] == 'capped' and m['anchored'] is False
    assert m['ceiling'] == pytest.approx(46.0, abs=0.05)

  # (h)
  def test_dropout_inside_the_hold_keeps_the_override(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 30, 70.0, self._lead(63))
    outs = self._run(ph, clk, 10, 70.0, self._sm())         # 0.5 s gap
    assert set(self._states(bus, 10)) == {'lead_hold'}
    assert all(o == pytest.approx(63 / 3.6) for o in outs)      # held at the lead's last speed
    self._run(ph, clk, 1, 70.0, self._lead(63))             # lead back: still ON
    assert bus[-1]['state'] == 'lead_override'

  def test_dropout_past_the_hold_releases(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 30, 70.0, self._lead(63))
    self._run(ph, clk, 30, 70.0, self._sm())                # 1.5 s gap
    states = self._states(bus, 30)
    assert states[0] == 'lead_hold' and states[-1] == 'capped'
    assert states.count('lead_hold') == pytest.approx(19, abs=1)
    self._run(ph, clk, 1, 70.0, self._lead(63))             # a lone tick: debounce again
    assert bus[-1]['state'] == 'capped'

  # (i)
  def test_safety_cap_mid_override_applies_exactly(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 30, 70.0, self._lead(63))
    self._sl(ph, 50, source=4, safety=True, cap=50)
    out = self._run(ph, clk, 1, 70.0, self._lead(63))[0]
    assert bus[-1]['state'] == 'capped'
    assert out == pytest.approx(50 / 3.6, abs=1e-6)
    assert ph._lead_on is False

  def test_safety_cap_inside_the_hold_applies_exactly(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 30, 70.0, self._lead(63))
    self._run(ph, clk, 6, 70.0, self._sm())
    assert bus[-1]['state'] == 'lead_hold'
    self._sl(ph, 50, source=4, safety=True, cap=50)
    out = self._run(ph, clk, 1, 70.0, self._sm())[0]
    assert out == pytest.approx(50 / 3.6, abs=1e-6) and bus[-1]['state'] == 'capped'

  def test_no_override_resumes_after_the_cap_clears(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 30, 70.0, self._lead(63))
    self._sl(ph, 50, source=4, safety=True, cap=50)
    self._run(ph, clk, 3, 70.0, self._sm())
    self._sl(ph, 40, source=2, road='')                     # cap cleared, lead absent
    self._run(ph, clk, 30, 70.0, self._sm())
    assert not {'lead_override', 'lead_hold'} & set(self._states(bus, 30))
    self._run(ph, clk, 8, 70.0, self._lead(63))             # re-qualifies: debounce again
    assert 'lead_override' not in self._states(bus, 8)
    self._run(ph, clk, 4, 70.0, self._lead(63))
    assert bus[-1]['state'] == 'lead_override'

  # (j)
  def test_gas_inside_the_hold_clears_it(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 30, 70.0, self._lead(63))
    self._run(ph, clk, 6, 70.0, self._sm())
    out = self._run(ph, clk, 1, 70.0, self._sm(gas=True))[0]
    assert bus[-1]['state'] == 'gas' and out == pytest.approx(101 / 3.6)
    assert ph._lead_on is False
    self._run(ph, clk, 30, 70.0, self._sm())                # gas released, lead gone
    assert not {'lead_override', 'lead_hold'} & set(self._states(bus, 30))

  # (k)
  @pytest.mark.parametrize('kw', [{'confirmed': False}, {'limit': 0}])
  def test_unconfirmed_or_no_limit_clears_it(self, ph, bus, monkeypatch, kw):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 30, 70.0, self._lead(63))
    assert ph._lead_on is True
    self._sl(ph, kw.get('limit', 40), source=2, road='', confirmed=kw.get('confirmed', True))
    self._run(ph, clk, 1, 70.0, self._lead(63))
    assert ph._lead_on is False and ph._lead_q_s == 0.0
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 5, 70.0, self._sm())
    assert 'lead_hold' not in self._states(bus, 5)

  # (l)
  def test_during_on_the_ceiling_follows_the_limit(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 80, 70.0, self._lead(63))
    on = [m for m in bus if m['state'] == 'lead_override']
    assert len(on) > 60
    assert all(m['anchored'] is False for m in bus)
    assert all(m['ceiling'] == pytest.approx(46.0, abs=0.05) for m in bus)

  # (m)
  def test_lead_speed_is_published(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    self._run(ph, clk, 1, 70.0, self._lead(63))
    assert bus[-1]['leadKph'] == pytest.approx(63.0, abs=0.05)
    self._run(ph, clk, 1, 70.0, self._sm())
    assert bus[-1]['leadKph'] == 0.0
    self._run(ph, clk, 1, 70.0, self._sm(lead_present=False, lead_vLead=50 / 3.6))
    assert bus[-1]['leadKph'] == 0.0

  # (n)
  @pytest.mark.parametrize('cap', [60, 55])
  def test_masked_safety_cap_bounds_the_override(self, ph, bus, monkeypatch, cap):
    """Limit 40 (guess), a curve/reactive cap ABOVE it that the daemon does not
    surface as safetyCapped: the override must not lift it."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=cap)
    outs = self._run(ph, clk, 30, 70.0, self._lead(63), v_cruise_kph=101.0)
    assert bus[-1]['state'] == 'lead_override'
    assert all(o <= cap / 3.6 + 1e-9 for o in outs[10:])
    assert outs[-1] == pytest.approx(cap / 3.6, abs=1e-6)
    outs = self._run(ph, clk, 10, 70.0, self._sm(), v_cruise_kph=101.0)   # hold
    assert bus[-1]['state'] == 'lead_hold'
    assert all(o == pytest.approx(cap / 3.6, abs=1e-6) for o in outs)

  def test_safety_cap_above_the_lead_is_not_binding(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=120)
    outs = self._run(ph, clk, 30, 70.0, self._lead(63), v_cruise_kph=101.0)
    assert outs[-1] == pytest.approx(63 / 3.6)

  # --- 2026-11-12 replay fixes: hysteresis on the enforced target, gas floor ---

  def test_hysteresis_lead_between_the_margins_never_turns_on(self, ph, bus, monkeypatch):
    """Route 538 seg 25-26: guessed 80 (target 88), car at 88, lead hovering
    86-92. Entry needs lead > target x 1.05; a lead oscillating between
    target x 1.02 and x 1.04 never qualifies."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=2, road='')
    for i in range(80):
      self._run(ph, clk, 1, 88.0, self._lead(88 * (1.02 if i % 2 else 1.04)))
    assert not {'lead_override', 'lead_hold'} & {m['state'] for m in bus}

  def test_hysteresis_once_on_a_lead_at_the_target_keeps_it(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=2, road='')
    self._run(ph, clk, 15, 88.0, self._lead(88 * 1.10))
    assert bus[-1]['state'] == 'lead_override'
    self._run(ph, clk, 60, 88.0, self._lead(88 * 1.01))     # x1.01 > x1.00: stays
    assert set(self._states(bus, 60)) == {'lead_override'}
    self._run(ph, clk, 5, 88.0, self._lead(88 * 0.99))      # below target: hold
    assert set(self._states(bus, 5)) == {'lead_hold'}

  def test_confirmed_limit_uses_the_target_trigger_too(self, ph, bus, monkeypatch):
    """Limit 80 source 1: target 88. A lead at 90 (> limit x 1.10 = 88, but
    < target x 1.05 = 92.4) no longer enters."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=1)
    self._run(ph, clk, 30, 80.0, self._lead(90))
    assert 'lead_override' not in {m['state'] for m in bus}
    self._run(ph, clk, 15, 80.0, self._lead(93))
    assert bus[-1]['state'] == 'lead_override'

  def test_gas_release_does_not_block_the_override(self, ph, bus, monkeypatch):
    """Route 538 seg 19 +24.5-31: the old gas floor kept the override off for 6 s
    after a gas press. There is no gas floor now: the override runs its normal
    0.5 s debounce right after the release."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 5, 61.0, self._sm(gas=True))
    self._run(ph, clk, 8, 61.0, self._lead(65))
    assert 'lead_override' not in self._states(bus, 8)
    self._run(ph, clk, 4, 61.0, self._lead(65))
    assert bus[-1]['state'] == 'lead_override'
    assert not hasattr(ph, '_gas_floor_ms')

  def test_gas_press_still_clears_the_override(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 15, 61.0, self._lead(65))
    assert ph._lead_on
    self._run(ph, clk, 1, 61.0, self._sm(gas=True, lead_present=True, lead_vLead=65 / 3.6))
    assert bus[-1]['state'] == 'gas' and ph._lead_on is False

  def test_release_after_a_gas_press(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='')
    self._run(ph, clk, 5, 61.0, self._sm(gas=True))
    self._run(ph, clk, 40, 61.0, self._lead(65))
    assert bus[-1]['state'] == 'lead_override'
    outs = self._run(ph, clk, 40, 61.0, self._sm())
    states = self._states(bus, 40)
    rel = next(i for i, st in enumerate(states) if st != 'lead_hold')
    assert outs[rel] * 3.6 >= 61.0 - 0.1
    flags = [m['anchored'] for m in bus[-40:]]
    assert flags[rel] is True and flags.count(True) == 1


  # --- gate 2 fixes: floor bound, release anchor bound, fail closed ---

  def test_override_is_bounded_by_the_cap_even_after_a_gas_press(self, ph, bus, monkeypatch):
    """Guess 40, safetyCap 50 (masked), driver gassed to 60 then released. The old
    gas floor held the override at 60; with no floors the cap bounds it at 50."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=50)
    self._run(ph, clk, 3, 60.0, self._sm(gas=True))
    outs = self._run(ph, clk, 40, 60.0, self._lead(63))
    assert 'lead_override' in self._states(bus, 40)
    assert all(o * 3.6 <= 50.0 + 0.1 for o in outs[15:])
    outs = self._run(ph, clk, 10, 60.0, self._sm())          # hold
    assert 'lead_hold' in self._states(bus, 10)
    assert all(o * 3.6 <= 50.0 + 0.1 for o in outs)

  def test_release_anchor_is_bounded_by_the_override_output(self, ph, bus, monkeypatch):
    """Override bounded at 50, car still at 58, lead gone: on hold expiry the
    output must not jump up to 58."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=50)
    outs_on = self._run(ph, clk, 40, 58.0, self._lead(63))
    assert outs_on[-1] == pytest.approx(50 / 3.6, abs=1e-6)
    outs = self._run(ph, clk, 40, 58.0, self._sm())
    prev = outs_on[-1]
    for o in outs:
      assert o <= prev + 1e-6, 'output rose'
      assert o * 3.6 <= 50.0 + 0.1
      prev = o

  def test_missing_safety_cap_field_fails_closed(self, ph, bus, monkeypatch):
    """An older daemon never publishes safetyCap: no override, no hold."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=None)            # no 'safetyCap' key
    outs = self._run(ph, clk, 40, 70.0, self._lead(63))
    assert not {'lead_override', 'lead_hold'} & set(self._states(bus, 40))
    assert all(o < 101 / 3.6 for o in outs)
    # also clears an ON override if the field disappears
    self._sl(ph, 40, source=2, road='', cap=0)
    self._run(ph, clk, 15, 70.0, self._lead(63))
    assert ph._lead_on
    self._sl(ph, 40, source=2, road='', cap=None)
    self._run(ph, clk, 1, 70.0, self._lead(63))
    assert ph._lead_on is False and bus[-1]['state'] == 'capped'

  def test_safety_cap_is_published_in_telemetry(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=60)
    self._run(ph, clk, 1, 50.0, self._sm())
    assert bus[-1]['safetyCap'] == 60
    self._sl(ph, 40, source=2, road='', cap=None)
    self._run(ph, clk, 1, 50.0, self._sm())
    assert bus[-1]['safetyCap'] == 0

  def test_a_tightening_masked_cap_bounds_the_override_at_once(self, ph, bus, monkeypatch):
    """Director's probe (2026-11-12): the car follows the lead to 70; a masked cap
    that then tightens to 60 must bound the override the same tick."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='A', cap=80)
    self._run(ph, clk, 15, 60.0, self._lead(70))
    assert bus[-1]['state'] == 'lead_override'
    self._run(ph, clk, 20, 70.0, self._lead(70))           # car follows the lead to 70
    self._sl(ph, 40, source=2, road='A', cap=60)           # cap tightens, still masked
    out = self._run(ph, clk, 1, 70.0, self._lead(70))[0]
    assert bus[-1]['state'] == 'lead_override'
    assert out == pytest.approx(60 / 3.6, abs=1e-6)
    outs = self._run(ph, clk, 40, 70.0, self._lead(70))
    assert all(o * 3.6 <= 60.1 for o in outs)


class TestSafetyCapBoundsTheCappedPath:
  """A safety cap ABOVE a guessed limit (safetyCap > 0, not safetyCapped) also
  bounds the capped / not_binding path, as a visible minimum cap would
  (follow-up of 118e078, 2026-11-12). Only a held GAS floor may stay above it.
  See DESIGN.md, the 2026-11-12 safety-cap bound paragraph.
  """
  _sm = TestCeilingInOnVCruise._sm
  _clock = TestCeilingInOnVCruise._clock
  _sl = TestLeadOverrideDebounced._sl
  _lead = TestLeadOverrideDebounced._lead
  _run = TestLeadOverrideDebounced._run
  _states = TestLeadOverrideDebounced._states

  @pytest.fixture
  def bus(self, ph):
    sent = []
    ph._pub = type("P", (), {"send": staticmethod(lambda d: sent.append(dict(d)))})()
    ph._pub_ok = True
    return sent

  def _drop(self, ph, clk, road, car, cap=0, n_hi=5, n_lo=20):
    """Guess 80 (target 88) for a few ticks, then 40, car at `car` km/h."""
    self._sl(ph, 80, source=2, road=road)
    self._run(ph, clk, n_hi, car, self._sm())
    self._sl(ph, 40, source=2, road=road, cap=cap)
    return self._run(ph, clk, n_lo, car, self._sm())

  # (a)
  def test_cap_above_the_descending_ceiling_binds_at_once(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._drop(ph, clk, '', 75.0)
    assert bus[-1]['safetyBound'] is False
    self._sl(ph, 40, source=2, road='', cap=60)
    out = self._run(ph, clk, 1, 75.0, self._sm())[0]
    assert out == pytest.approx(60 / 3.6, abs=1e-6)
    assert bus[-1]['ceiling'] == pytest.approx(60.0, abs=0.01)
    assert bus[-1]['safetyBound'] is True and bus[-1]['state'] == 'capped'

  # (b)
  def test_cap_clearing_never_raises_the_output(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._drop(ph, clk, '', 75.0)
    self._sl(ph, 40, source=2, road='', cap=60)
    prev = self._run(ph, clk, 5, 75.0, self._sm())[-1]
    self._sl(ph, 40, source=2, road='', cap=0)
    for o in self._run(ph, clk, 60, 75.0, self._sm()):
      assert o <= prev + 1e-9
      assert o - prev >= -ph.CEIL_A_DOWN * DT - 1e-6
      prev = o

  # (c)
  def test_descending_output_is_bounded_by_the_cap(self, ph, bus, monkeypatch):
    """No baseline floor holds the car at v_ego any more: the output is the descending
    ceiling, and a masked cap bounds it at once."""
    clk = self._clock(ph, monkeypatch)
    outs = self._drop(ph, clk, 'A', 70.0)
    assert 69.0 < outs[-1] * 3.6 < 70.0     # anchored at v_ego, descending at <= 0.5 m/s2 (no hold)
    self._sl(ph, 40, source=2, road='A', cap=60)
    out = self._run(ph, clk, 1, 70.0, self._sm())[0]
    assert out == pytest.approx(60 / 3.6, abs=1e-6) and bus[-1]['safetyBound'] is True

  # (d)
  def test_gas_release_above_the_cap_is_bounded_too(self, ph, bus, monkeypatch):
    """The old held gas floor could stay above the cap (user decision 2026-11-12);
    the floors are retired, so the cap bounds the output after the release."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=60)
    self._run(ph, clk, 3, 65.0, self._sm(gas=True))
    out = self._run(ph, clk, 10, 65.0, self._sm())
    assert out[0] * 3.6 == pytest.approx(60.0, abs=0.1)     # the anchor is clamped to the cap, then descends
    assert all(o * 3.6 <= 60.0 + 1e-6 for o in out) and out == sorted(out, reverse=True)
    assert any(m['safetyBound'] for m in bus)

  # (e)
  @pytest.mark.parametrize('cap', [90, 120])
  def test_cap_above_the_ceiling_is_identical_to_no_cap(self, ph, bus, monkeypatch, cap):
    clk = self._clock(ph, monkeypatch)
    base = self._drop(ph, clk, '', 75.0, cap=0, n_lo=60)
    ph._reset_all()
    with_cap = self._drop(ph, clk, '', 75.0, cap=cap, n_lo=60)
    assert with_cap == base
    assert not any(m['safetyBound'] for m in bus)

  # (f)
  def test_missing_field_is_identical_to_today(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    base = self._drop(ph, clk, 'A', 70.0, cap=0, n_lo=40)
    ph._reset_all()
    ph._road_id = ''
    ph._baseline_ms = None
    none = self._drop(ph, clk, 'A', 70.0, cap=None, n_lo=40)
    assert none == base
    assert not any(m['safetyBound'] for m in bus)

  # (g)
  def test_named_road_lead_release_is_bounded_by_the_cap(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._drop(ph, clk, 'A', 70.0, cap=60, n_lo=1)
    self._run(ph, clk, 30, 70.0, self._lead(63))
    assert bus[-1]['state'] == 'lead_override'
    outs = self._run(ph, clk, 40, 70.0, self._sm())
    assert 'capped' in self._states(bus, 40)
    rel = next(i for i, st in enumerate(self._states(bus, 40)) if st != 'lead_hold')
    assert all(o * 3.6 <= 60.0 + 0.1 for o in outs[rel:])

  # (h)
  def test_tightening_cap_applies_the_same_tick(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._drop(ph, clk, '', 75.0)
    self._sl(ph, 40, source=2, road='', cap=60)
    self._run(ph, clk, 5, 75.0, self._sm())
    self._sl(ph, 40, source=2, road='', cap=50)
    out = self._run(ph, clk, 1, 75.0, self._sm())[0]
    assert out == pytest.approx(50 / 3.6, abs=1e-6) and bus[-1]['safetyBound'] is True

  # (i)
  def test_gas_press_suspends_the_bound(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._drop(ph, clk, '', 75.0)
    self._sl(ph, 40, source=2, road='', cap=60)
    self._run(ph, clk, 3, 75.0, self._sm())
    out = self._run(ph, clk, 1, 75.0, self._sm(gas=True))[0]
    assert out == pytest.approx(101 / 3.6) and bus[-1]['state'] == 'gas'
    assert bus[-1]['safetyBound'] is False

  # (j)
  def test_lead_release_on_the_tick_a_cap_appears(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='A', cap=0)
    self._run(ph, clk, 30, 75.0, self._lead(63))
    self._run(ph, clk, 19, 75.0, self._sm())
    assert bus[-1]['state'] == 'lead_hold'
    self._sl(ph, 40, source=2, road='A', cap=60)
    rel = self._run(ph, clk, 1, 75.0, self._sm())[0]
    assert bus[-1]['state'] == 'capped'
    assert rel * 3.6 <= 60.0 + 0.1
    self._sl(ph, 40, source=2, road='A', cap=0)             # cap clears next tick
    for o in self._run(ph, clk, 20, 75.0, self._sm()):
      assert o * 3.6 <= 60.0 + 0.1

  # (k) / (l)
  def _floor_release_setup(self, ph, clk):
    self._drop(ph, clk, 'A', 70.0)
    self._sl(ph, 40, source=2, road='A', cap=60)
    return self._run(ph, clk, 5, 70.0, self._sm())[-1]

  def test_floor_release_with_the_cap_on_stays_under_it(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    prev = self._floor_release_setup(ph, clk)
    assert prev * 3.6 == pytest.approx(60.0, abs=0.1)
    self._sl(ph, 40, source=2, road='B', cap=60)            # new road drops the baseline floor
    for o in self._run(ph, clk, 40, 70.0, self._sm()):
      assert o * 3.6 <= 60.0 + 0.1

  def test_floor_release_with_the_cap_clearing_never_rises(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    prev = self._floor_release_setup(ph, clk)
    self._sl(ph, 40, source=2, road='B', cap=0)
    for o in self._run(ph, clk, 40, 70.0, self._sm()):
      assert o <= prev + 1e-9
      prev = o

  # (m)
  def test_unflagged_cap_at_the_guess_binds_without_the_offset(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=40)
    outs = self._run(ph, clk, 100, 50.0, self._sm())
    assert all(o == pytest.approx(40 / 3.6, abs=1e-6) for o in outs)

  # (n)
  def test_fresh_drop_and_cap_on_the_same_tick(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=2, road='')
    self._run(ph, clk, 5, 75.0, self._sm())
    self._sl(ph, 40, source=2, road='', cap=60)
    out = self._run(ph, clk, 1, 75.0, self._sm())[0]
    assert out == pytest.approx(60 / 3.6, abs=1e-6)
    assert bus[-1]['ceiling'] <= 60.0 + 0.01

  # (o)
  def test_masked_cap_becoming_visible_is_continuous(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._drop(ph, clk, '', 75.0)
    self._sl(ph, 40, source=2, road='', cap=60)
    masked = self._run(ph, clk, 10, 75.0, self._sm())
    self._sl(ph, 60, source=4, safety=True, road='', cap=60)
    visible = self._run(ph, clk, 10, 75.0, self._sm())
    # Masked: clamped to the cap, then the ceiling keeps descending toward the
    # guess (<= 0.5 m/s2); visible: the cap is assigned directly. No step at the
    # hand-over beyond that small descent (0.2 km/h here), none of the 15 km/h
    # the unbounded path allowed.
    assert all(59.5 <= o * 3.6 <= 60.0 + 1e-6 for o in masked)
    assert all(o == pytest.approx(60 / 3.6, abs=1e-6) for o in visible)
    assert abs(visible[0] - masked[-1]) * 3.6 <= 0.5

  def test_safety_bound_is_true_on_a_bounded_override(self, ph, bus, monkeypatch):
    """Route 539 seg 19 +5.9: a curve cap stepping an override tick 60 -> 50 was
    logged with safetyBound False."""
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=60)
    self._run(ph, clk, 30, 70.0, self._lead(63))
    assert bus[-1]['state'] == 'lead_override' and bus[-1]['safetyBound'] is True
    self._run(ph, clk, 5, 70.0, self._sm())
    assert bus[-1]['state'] == 'lead_hold' and bus[-1]['safetyBound'] is True

  @pytest.mark.parametrize('cap', [0, 120])
  def test_safety_bound_is_false_on_an_unbounded_override(self, ph, bus, monkeypatch, cap):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2, road='', cap=cap)           # 0 = none, 120 > v_cruise
    outs = self._run(ph, clk, 30, 70.0, self._lead(63))
    assert bus[-1]['state'] == 'lead_override' and outs[-1] == pytest.approx(63 / 3.6)
    assert bus[-1]['safetyBound'] is False
    self._run(ph, clk, 5, 70.0, self._sm())
    assert bus[-1]['state'] == 'lead_hold' and bus[-1]['safetyBound'] is False

  def test_safety_bound_defaults_false_on_every_path(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    ph._sl_data = None
    self._run(ph, clk, 1, 50.0, self._sm())
    self._sl(ph, 40, source=2, road='', confirmed=False)
    self._run(ph, clk, 1, 50.0, self._sm())
    assert [m['safetyBound'] for m in bus] == [False, False]


class TestExitIntentRetired:
  """Exit intent (a right blinker before a lower guess released the baseline floor) is
  retired with the floor: a VISION drop now passes the daemon's hold and descends at
  CEIL_A_DOWN from the car's speed whatever the blinkers do."""
  _sm = TestCeilingInOnVCruise._sm
  _sl = TestCeilingInOnVCruise._sl
  _clock = TestCeilingInOnVCruise._clock

  @pytest.mark.parametrize('right,left', [(False, False), (True, False), (False, True), (True, True)])
  def test_blinkers_change_nothing_on_a_drop(self, ph, monkeypatch, right, left):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, source=2, road='A')
    outs = []
    for i in range(300):
      clk['t'] += DT
      if i == 10:
        self._sl(ph, 40, source=2, road='A')
      outs.append(ph.on_v_cruise(120 / 3.6, 70 / 3.6, self._sm(right=right, left=left)))
    for a, b in zip(outs[12:], outs[13:]):
      assert b <= a + 1e-9 and a - b <= ph.CEIL_A_DOWN * DT + 1e-9
    assert outs[-1] < 70 / 3.6 - 0.5, 'no floor holds the car at v_ego'
    assert not hasattr(ph, '_exit_intent') and not hasattr(ph, '_right_blink_t')

  def test_exit_release_is_not_in_the_telemetry(self, ph, monkeypatch):
    sent = []
    ph._pub = type("P", (), {"send": staticmethod(lambda d: sent.append(dict(d)))})()
    ph._pub_ok = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, source=2)
    clk['t'] += DT
    ph.on_v_cruise(100 / 3.6, 20.0, self._sm(right=True))
    assert 'exitRelease' not in sent[-1]


class TestMaxBlockPlanner:
  """MAX block (spec 2026-12-17): the planner targets the daemon's maxKph, raises above the
  driver's set speed only while the card hook's heartbeat is fresh, applies the lead rules
  per source label (decision C), and keeps only the CURVE cap in manual mode."""
  _sm = TestCeilingInOnVCruise._sm
  _clock = TestCeilingInOnVCruise._clock

  @pytest.fixture
  def bus(self, ph):
    sent = []
    ph._pub = type("P", (), {"send": staticmethod(lambda d: sent.append(dict(d)))})()
    ph._pub_ok = True
    return sent

  def _sl(self, ph, limit=80, label='OSM', max_kph=None, **kw):
    ph._sl_data = mk_state(limit, label=label, **kw)
    if max_kph is not None:
      ph._sl_data['maxKph'] = max_kph

  def _run(self, ph, clk, n, v_cruise_kph, v_ego_kph, sm=None):
    outs = []
    for _ in range(n):
      clk['t'] += DT
      outs.append(ph.on_v_cruise(v_cruise_kph / 3.6, v_ego_kph / 3.6, sm or self._sm()))
    return outs

  def _lead(self, kph):
    return self._sm(lead_present=True, lead_vLead=kph / 3.6)

  # --- raise, fail closed ---------------------------------------------------

  def test_raises_above_v_cruise_with_heartbeat(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')                               # MAX 88
    out = self._run(ph, clk, 1, 60.0, 60.0)[0]
    assert out == pytest.approx(88 / 3.6, abs=1e-6)
    assert bus[-1]['state'] == 'raised' and bus[-1]['raiseAllowed'] is True

  def test_raise_stays_inside_the_stock_set_speed_range(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 160, 'OSM')                              # MAX 176
    assert self._run(ph, clk, 1, 100.0, 100.0)[0] == pytest.approx(145 / 3.6, abs=1e-6)

  def test_no_seed_heartbeat_no_raise(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)                    # card hook absent: no heartbeat
    self._sl(ph, 80, 'OSM')
    out = self._run(ph, clk, 1, 60.0, 60.0)[0]
    assert out == pytest.approx(60 / 3.6, abs=1e-6)
    assert bus[-1]['state'] == 'not_binding' and bus[-1]['raiseAllowed'] is False

  def test_lower_only_still_caps_at_max(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    assert self._run(ph, clk, 1, 100.0, 60.0)[0] == pytest.approx(88 / 3.6, abs=1e-6)

  def test_heartbeat_going_stale_stops_the_raise(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    assert self._run(ph, clk, 1, 60.0, 60.0)[0] == pytest.approx(88 / 3.6, abs=1e-6)
    ph._refresh = False                                   # the card hook stops beating
    last = ph._alive_t
    outs = self._run(ph, clk, 30, 60.0, 60.0)             # 1.5 s later
    assert outs[0] == pytest.approx(88 / 3.6, abs=1e-6)   # still inside the 1.0 s
    assert outs[-1] < 88 / 3.6 - 0.05                     # past it: coming down (no one-tick step, see TestNoStepWhenTheTargetDrops)
    outs = self._run(ph, clk, 600, 60.0, 60.0)
    assert outs[-1] == pytest.approx(60 / 3.6, abs=1e-6)
    assert ph._alive_t == last

  @pytest.mark.parametrize('payload', [{'t': 0.0, 'alive': False}, {'t': 0.0}, {'alive': False, 't': 1e9}, {}, 'junk'])
  def test_revoked_or_malformed_heartbeat_is_none(self, ph, bus, monkeypatch, payload):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    ph._refresh = False
    ph._sl_data_t = clk['t']
    ph._alive_data, ph._alive_t = payload, clk['t']
    assert ph.on_v_cruise(60 / 3.6, 60 / 3.6, self._sm()) == pytest.approx(60 / 3.6, abs=1e-6)
    assert bus[-1]['raiseAllowed'] is False

  def test_old_payload_t_is_not_a_heartbeat_even_if_just_received(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    ph._refresh = False
    ph._sl_data_t = clk['t']
    ph._alive_data, ph._alive_t = {'t': clk['t'] - 5.0}, clk['t']
    assert ph.on_v_cruise(60 / 3.6, 60 / 3.6, self._sm()) == pytest.approx(60 / 3.6, abs=1e-6)

  def test_stale_state_passthrough(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    ph._refresh = False
    ph._sl_data_t = clk['t'] - 1.5
    ph._alive_data, ph._alive_t = {'t': clk['t']}, clk['t']
    assert ph.on_v_cruise(100 / 3.6, 60 / 3.6, self._sm()) == pytest.approx(100 / 3.6)
    assert bus[-1]['state'] == 'stale' and ph._ceiling_ms is None

  def test_old_daemon_without_max_fields_is_passthrough(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    ph._sl_data = {'confirmed': True, 'speedLimit': 80, 'safetyCapped': False, 'source': 2, 'safetyCap': 0}
    assert self._run(ph, clk, 1, 100.0, 60.0)[0] == pytest.approx(100 / 3.6)
    assert bus[-1]['state'] == 'no_data'

  def test_raise_is_not_ceilinged_by_v_cruise_but_a_curve_still_is(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 70, 'CURVE', source=4, safety=True)      # curve cap 70, no offset
    assert self._run(ph, clk, 1, 100.0, 80.0)[0] == pytest.approx(70 / 3.6, abs=1e-6)
    self._sl(ph, 80, 'OSM')
    assert self._run(ph, clk, 1, 60.0, 60.0)[0] == pytest.approx(88 / 3.6, abs=1e-6)   # rises at once

  # --- descent ---------------------------------------------------------------

  def test_drop_descends_at_half_mps2(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    self._run(ph, clk, 5, 88.0, 88.0)
    self._sl(ph, 40, 'OSM')                               # MAX 88 -> 46
    outs = self._run(ph, clk, 900, 46.0, 88.0)
    prev = 88 / 3.6
    for o in outs:
      assert o <= prev + 1e-9 and prev - o <= ph.CEIL_A_DOWN * DT + 1e-9
      prev = o
    assert outs[-1] == pytest.approx(46 / 3.6, abs=1e-6)
    assert min(b - a for a, b in zip(outs, outs[1:])) < -0.45 * DT   # it did reach the peak rate

  def test_gas_release_descends_to_max(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    self._run(ph, clk, 10, 88.0, 100.0, sm=self._sm(gas=True))
    outs = self._run(ph, clk, 600, 88.0, 100.0)
    assert outs[0] >= 100 / 3.6 - ph.CEIL_A_DOWN * DT - 1e-9
    assert outs[-1] == pytest.approx(88 / 3.6, abs=1e-6)

  def test_manual_to_speedlimitd_above_max_anchors(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM', confirmed=False)
    self._run(ph, clk, 5, 100.0, 100.0)
    self._sl(ph, 80, 'OSM')
    out = self._run(ph, clk, 1, 88.0, 100.0)[0]
    assert out == pytest.approx(100 / 3.6, abs=1e-6)

  # --- lead rules per label ----------------------------------------------------

  def test_lead_cannot_exceed_osm_max(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM')
    outs = self._run(ph, clk, 60, 88.0, 88.0, sm=self._lead(110))
    assert all(o == pytest.approx(88 / 3.6, abs=1e-6) for o in outs)
    assert {m['state'] for m in bus} <= {'not_binding'}

  def test_lead_manual_hard_limit(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 80, 'OSM', confirmed=False)              # manual: MAX is the driver's set speed
    outs = self._run(ph, clk, 60, 80.0, 80.0, sm=self._lead(110))
    assert all(o == pytest.approx(80 / 3.6, abs=1e-6) for o in outs)
    assert bus[-1]['state'] == 'manual'

  def test_lead_curve_cap_bounds(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 60, 'CURVE', source=4, safety=True, cap=60)
    outs = self._run(ph, clk, 60, 100.0, 60.0, sm=self._lead(110))
    assert all(o == pytest.approx(60 / 3.6, abs=1e-6) for o in outs)

  def test_lead_vision_bounded_by_safety_cap(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, 'VISION', cap=60)                    # MAX 46, a curve cap of 60 above it
    outs = self._run(ph, clk, 40, 46.0, 60.0, sm=self._lead(100))
    assert bus[-1]['state'] == 'lead_override'
    assert outs[-1] == pytest.approx(60 / 3.6, abs=1e-6) and bus[-1]['safetyBound'] is True

  def test_lead_vision_capped_at_lead_last_speed(self, ph, bus, monkeypatch):
    """Decision C: lead 100 over a VISION MAX of 80 -> 100; the lead follows its own speed,
    never more; lead lost -> held for the hold, then descends to MAX at CEIL_A_DOWN."""
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 70, 'VISION', max_kph=80)
    self._run(ph, clk, 5, 80.0, 80.0)
    outs = self._run(ph, clk, 40, 80.0, 100.0, sm=self._lead(100))
    assert bus[-1]['state'] == 'lead_override'
    assert outs[-1] == pytest.approx(100 / 3.6, abs=1e-6)
    outs = self._run(ph, clk, 10, 80.0, 100.0, sm=self._lead(110))   # lead speeds up: follows it
    assert outs[-1] == pytest.approx(110 / 3.6, abs=1e-6)
    outs = self._run(ph, clk, 400, 80.0, 100.0, sm=self._lead(90))   # lead slows, still above MAX:
    assert outs[-1] == pytest.approx(90 / 3.6, abs=1e-6)             # the cap follows it down, gently
    assert all(a - b <= ph.CEIL_A_DOWN * DT + 1e-6 for a, b in zip(outs, outs[1:]))
    outs = self._run(ph, clk, 10, 80.0, 100.0, sm=self._sm())        # lead lost, 0.5 s into the hold
    assert bus[-1]['state'] == 'lead_hold'
    assert all(o == pytest.approx(90 / 3.6, abs=1e-6) for o in outs)
    outs = self._run(ph, clk, 700, 80.0, 100.0)
    prev = outs[0]
    for o in outs[1:]:
      assert o <= prev + 1e-9 and prev - o <= ph.CEIL_A_DOWN * DT + 1e-9
      prev = o
    assert outs[0] >= 90 / 3.6 - ph.CEIL_A_DOWN * DT - 1e-9, 'released without a step'
    assert outs[-1] == pytest.approx(80 / 3.6, abs=1e-6)

  def test_lead_vision_without_heartbeat_is_bounded_by_the_set_speed(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 70, 'VISION', max_kph=80)
    outs = self._run(ph, clk, 40, 85.0, 100.0, sm=self._lead(100))
    assert bus[-1]['state'] == 'lead_override'
    assert outs[-1] == pytest.approx(85 / 3.6, abs=1e-6)          # never above the driver's set speed

  # --- manual mode ----------------------------------------------------------------

  def test_manual_mode_curve_cap_applies(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 75, 'CURVE', source=4, safety=True, confirmed=False)
    ph._sl_data.update(mode='manual', maxKph=75, maxLabel='CURVE')
    out = self._run(ph, clk, 1, 100.0, 90.0)[0]
    assert out == pytest.approx(75 / 3.6, abs=1e-6) and bus[-1]['state'] == 'capped'
    assert bus[-1]['mode'] == 'manual' and bus[-1]['maxLabel'] == 'CURVE'

  def test_manual_mode_curve_cap_above_set_speed_changes_nothing(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 75, 'CURVE', confirmed=False)
    ph._sl_data.update(mode='manual', maxKph=75, maxLabel='CURVE')
    assert self._run(ph, clk, 1, 70.0, 70.0)[0] == pytest.approx(70 / 3.6, abs=1e-6)

  def test_manual_mode_passthrough_without_curve(self, ph, bus, monkeypatch):
    ph._heartbeat_on = True
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 40, 'OSM', confirmed=False)
    outs = self._run(ph, clk, 20, 130.0, 100.0)
    assert all(o == pytest.approx(130 / 3.6) for o in outs) and bus[-1]['state'] == 'manual'
    assert ph._ceiling_ms is None

  def test_manual_mode_gas_suspends_the_curve_cap(self, ph, bus, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._sl(ph, 75, 'CURVE', confirmed=False)
    ph._sl_data.update(mode='manual', maxKph=75, maxLabel='CURVE')
    assert self._run(ph, clk, 1, 100.0, 90.0, sm=self._sm(gas=True))[0] == pytest.approx(100 / 3.6)


class TestNoStepWhenTheTargetDrops:
  """Gate 2 (2026-12-17): any transition that lowers the output from ABOVE the set speed
  (speedlimitd -> manual by tap / RESUME / stalk latch, stale state, heartbeat loss during a
  lead override or a descent) descends at <= CEIL_A_DOWN from the previous output: continuous,
  never a one-tick step. The held output is anchored at min(previous output, max(v_ego, new
  target)) (gate 2 re-check): a car AT the output sees a perfectly continuous descent; a car
  below it gets the cap brought down to where it is (no change in the setpoint gap) and never
  accelerates after the driver asked to hold or slow. Curve caps stay immediate, and a
  driver's own set-speed step (not above the set speed before) is untouched."""
  _sm = TestCeilingInOnVCruise._sm
  _clock = TestCeilingInOnVCruise._clock

  def _lead(self, kph):
    return self._sm(lead_present=True, lead_vLead=kph / 3.6)

  def _t(self, ph, clk, v_cruise_kph, v_ego_kph, sm=None, n=1):
    outs = []
    for _ in range(n):
      clk['t'] += DT
      outs.append(ph.on_v_cruise(v_cruise_kph / 3.6, v_ego_kph / 3.6, sm or self._sm()))
    return outs

  def _no_step(self, outs, first_prev):
    """No tick lowers the output by more than the descent rate (it may rise: a set speed above it)."""
    prev = first_prev
    for o in outs:
      assert prev - o <= ph_A_DOWN * DT + 1e-6, f'output stepped {prev - o:.3f} m/s in one tick'
      prev = o

  def _override(self, ph, clk, v_ego_kph=100):
    """VISION MAX 46, lead 100, car AT the output (100): output follows the lead to 100."""
    ph._heartbeat_on = True
    ph._sl_data = mk_state(40, label='VISION')
    outs = self._t(ph, clk, 46, v_ego_kph, sm=self._lead(100), n=40)
    assert outs[-1] == pytest.approx(100 / 3.6, abs=1e-6) and ph._sl_data['maxKph'] == 46
    return outs[-1]

  def _anchored(self, ph, outs, v_ego_kph, target_kph):
    """First tick at most max(v_ego, target); never above it again; no further step."""
    cap = max(v_ego_kph, target_kph) / 3.6 + 1e-6
    assert outs[0] <= cap, f'first tick {outs[0] * 3.6:.1f} above max(v_ego, target)'
    assert all(o <= cap for o in outs)
    self._no_step(outs[1:], outs[0])

  @pytest.mark.parametrize('via', ['tap', 'resume'])
  def test_tap_or_resume_to_manual_during_a_lead_override(self, ph, monkeypatch, via):
    clk = self._clock(ph, monkeypatch)
    prev = self._override(ph, clk)
    ph._sl_data = mk_state(40, label='VISION', confirmed=False)     # mode -> manual (toggle_confirm == set_mode)
    # the card hook starts manual at the current speed: set speed = round(vEgo) = 100 = the output
    outs = self._t(ph, clk, 100, 100, sm=self._lead(100), n=100)
    self._no_step(outs, prev)
    assert all(o == pytest.approx(100 / 3.6, abs=1e-6) for o in outs)

  def test_stalk_latch_tick(self, ph, monkeypatch):
    """The card hook latched on the stalk press: no heartbeat, set speed 47, daemon still speedlimitd."""
    clk = self._clock(ph, monkeypatch)
    prev = self._override(ph, clk)
    ph._heartbeat_on = False
    ph._alive_data = ph._alive_t = None
    # stalk '-' seeds vEgo (100) before the stock step: set speed 99
    outs = self._t(ph, clk, 99, 100, sm=self._lead(100), n=700)
    self._no_step(outs, prev)
    assert outs[0] > 99.9 / 3.6 and outs[-1] == pytest.approx(99 / 3.6, abs=1e-6)

  def test_stale_state_during_a_lead_override(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    prev = self._override(ph, clk)
    ph._refresh = False
    ph._sl_data_t = clk['t']                 # last fresh stamp; goes stale after 1 s
    outs = self._t(ph, clk, 46, 100, sm=self._lead(100), n=700)
    states = [o for o in outs]
    assert ph._ceiling_ms is None            # stale: passthrough
    self._no_step(outs, prev)
    assert outs[-1] == pytest.approx(46 / 3.6, abs=1e-6)

  def test_tap_with_the_car_far_below_the_output(self, ph, monkeypatch):  # kept: first tick + no step
    """Repro (gate 2 re-check): catching up to a lead at 100 with the car at 70, tap -> manual
    (set speed = 70). The output must come down to 70 at once and the car must not accelerate."""
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk, v_ego_kph=70)
    ph._sl_data = mk_state(40, label='VISION', confirmed=False)
    outs = self._t(ph, clk, 70, 70, sm=self._lead(100), n=100)
    self._anchored(ph, outs, 70, 70)
    assert outs[-1] == pytest.approx(70 / 3.6, abs=1e-6)

  def test_stalk_minus_with_the_car_far_below_the_output(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk, v_ego_kph=70)
    ph._heartbeat_on = False
    ph._alive_data = ph._alive_t = None
    outs = self._t(ph, clk, 69, 70, sm=self._lead(100), n=400)      # latch tick: set speed 69, still speedlimitd
    self._anchored(ph, outs, 70, 69)
    assert outs[-1] == pytest.approx(69 / 3.6, abs=1e-6)

  def test_tap_at_v_ego_70_under_an_override_of_100(self, ph, monkeypatch):
    """User simplification: a switch to manual sets the set speed to vEgo and the manual path
    uses it directly - no ease-down guard, next-tick output <= 70."""
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk, v_ego_kph=70)
    ph._sl_data = mk_state(40, label='VISION', confirmed=False)
    outs = self._t(ph, clk, 70, 70, sm=self._lead(100), n=50)
    assert all(o == pytest.approx(70 / 3.6, abs=1e-6) for o in outs)

  def test_stalk_plus_at_v_ego_70_under_an_override_of_100(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk, v_ego_kph=70)
    ph._heartbeat_on = False
    ph._alive_data = ph._alive_t = None
    outs = self._t(ph, clk, 71, 70, sm=self._lead(100), n=50)      # vEgo 70 + 1, mode not yet acked
    assert all(o <= 71 / 3.6 + 1e-6 for o in outs)
    assert outs[0] == pytest.approx(71 / 3.6, abs=1e-6)

  def test_late_vego_seed_uses_v_ego_not_the_old_target(self, ph, monkeypatch):
    """The daemon's manual state reaches plannerd before the card's vEgo seed: for that tick (set
    speed still the speedlimitd one) the output is v_ego - not the old MAX 46, which would brake."""
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk, v_ego_kph=70)
    ph._sl_data = mk_state(40, label='VISION', confirmed=False)
    outs = self._t(ph, clk, 46, 70, sm=self._lead(100), n=3)      # seed not there yet
    assert all(o == pytest.approx(70 / 3.6, abs=1e-6) for o in outs)
    outs = self._t(ph, clk, 70, 70, sm=self._lead(100), n=3)      # seed arrives
    assert all(o == pytest.approx(70 / 3.6, abs=1e-6) for o in outs)

  def test_the_late_seed_grace_ends(self, ph, monkeypatch):
    """No seed ever (card hook gone): after 0.3 s the manual path is a plain passthrough."""
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk, v_ego_kph=70)
    ph._sl_data = mk_state(40, label='VISION', confirmed=False)
    outs = self._t(ph, clk, 46, 70, sm=self._lead(100), n=12)
    assert outs[0] == pytest.approx(70 / 3.6, abs=1e-6)
    assert outs[-1] == pytest.approx(46 / 3.6, abs=1e-6)

  def test_stale_state_with_the_car_far_below_the_output(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk, v_ego_kph=70)
    ph._refresh = False
    ph._sl_data_t = clk['t'] - 5.0           # already stale
    outs = self._t(ph, clk, 70, 70, sm=self._lead(100), n=100)
    self._anchored(ph, outs, 70, 70)

  def test_lead_slows_then_leaves_the_cap_follows_the_lead_down(self, ph, monkeypatch):
    """Decision C with a braking lead: the cap is the lead's LAST speed, not the guard's old
    output. Lead 100 -> 60 with the car following, then the lead leaves: the car never rises
    above the lead's last speed (60) on its way down to MAX 46."""
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk)
    v, lead = 100.0, 100.0
    outs = []
    for _ in range(400):                                     # lead brakes at 2 m/s2, the car follows it
      lead = max(60.0, lead - 2 * 3.6 * DT)
      o = self._t(ph, clk, 46, v, sm=self._lead(lead))[0]
      v = max(60.0, v - 2 * 3.6 * DT)
      outs.append(o)
    assert outs[-1] <= 60 / 3.6 + 1e-6, 'the cap lags the lead it follows'
    assert ph._lead_speed_ms == pytest.approx(60 / 3.6, abs=1e-6)
    after = self._t(ph, clk, 46, 60, sm=self._sm(), n=900)    # the lead leaves
    assert all(o <= 60 / 3.6 + 1e-6 for o in after), 'the cap rose above the lead\'s last speed'
    self._no_step(after, outs[-1])
    assert after[-1] == pytest.approx(46 / 3.6, abs=1e-6)

  def test_heartbeat_loss_during_a_descent(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    ph._heartbeat_on = True
    ph._sl_data = mk_state(120, label='OSM')                        # MAX 132
    self._t(ph, clk, 132, 120, n=5)
    ph._sl_data = mk_state(80, label='OSM')                         # MAX 88: descending at 0.5 m/s2
    outs = self._t(ph, clk, 88, 120, n=20)
    assert outs[-1] > 118 / 3.6
    prev = outs[-1]
    ph._heartbeat_on = False
    ph._alive_data = ph._alive_t = None
    outs = self._t(ph, clk, 88, 120, n=700)                         # lower-only now: min(set speed 88, ceiling)
    self._no_step(outs, prev)
    assert outs[-1] == pytest.approx(88 / 3.6, abs=1e-6)

  def test_tap_to_manual_during_an_osm_descent(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    ph._heartbeat_on = True
    ph._sl_data = mk_state(120, label='OSM')
    self._t(ph, clk, 132, 120, n=5)
    ph._sl_data = mk_state(80, label='OSM')
    prev = self._t(ph, clk, 88, 120, n=20)[-1]
    ph._sl_data = mk_state(80, label='OSM', confirmed=False)
    outs = self._t(ph, clk, 120, 120, n=700)             # manual starts at the current speed (120)
    self._no_step(outs, prev)
    assert outs[-1] == pytest.approx(120 / 3.6, abs=1e-6)

  def test_a_curve_cap_is_still_immediate_while_raised(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk)
    ph._sl_data = mk_state(60, label='CURVE', source=4, safety=True, cap=60)
    out = self._t(ph, clk, 46, 95, sm=self._lead(100))[0]
    assert out == pytest.approx(60 / 3.6, abs=1e-6)

  def test_a_masked_safety_cap_is_still_immediate_while_raised(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    ph._heartbeat_on = True
    ph._sl_data = mk_state(40, label='VISION', cap=80)
    self._t(ph, clk, 46, 95, sm=self._lead(100), n=40)
    ph._sl_data = mk_state(40, label='VISION', cap=60)
    out = self._t(ph, clk, 46, 95, sm=self._lead(100))[0]
    assert out == pytest.approx(60 / 3.6, abs=1e-6)

  def test_a_driver_set_speed_step_is_not_smoothed(self, ph, monkeypatch):
    """Not raised before (output == set speed): stock behaviour, no ramp."""
    clk = self._clock(ph, monkeypatch)
    ph._sl_data = mk_state(80, label='OSM', confirmed=False)       # manual passthrough
    self._t(ph, clk, 100, 90, n=5)
    assert self._t(ph, clk, 80, 90)[0] == pytest.approx(80 / 3.6, abs=1e-6)

  def test_gas_press_drops_the_guard(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._override(ph, clk)
    ph._sl_data = mk_state(40, label='VISION', confirmed=False)
    self._t(ph, clk, 95, 95, sm=self._sm(gas=True), n=3)
    out = self._t(ph, clk, 95, 95)[0]                              # released: plain manual passthrough
    assert out == pytest.approx(95 / 3.6, abs=1e-6)


class TestPublishedDescentRate:
  """Exit slowdown (2026-12-23): the daemon publishes `descent`, 0.5 or 0.8 m/s2. The hook clamps it to
  0.5..0.8 and falls back to 0.5 whenever it cannot trust it."""
  _sm = TestCeilingInOnVCruise._sm
  _clock = TestCeilingInOnVCruise._clock
  _t = TestNoStepWhenTheTargetDrops._t

  def _state(self, limit, label='EXIT', **kw):
    d = mk_state(limit, label=label)
    d.update(kw)
    return d

  def _descend(self, ph, clk, n=200, **kw):
    """MAX 88 -> 46 with the car at 88, set speed seeded at MAX. Returns the output per tick (m/s)."""
    ph._heartbeat_on = True
    ph._sl_data = self._state(80)
    self._t(ph, clk, 88, 88, n=5)
    ph._sl_data = self._state(40, **kw)
    return self._t(ph, clk, 46, 88, n=n)

  @staticmethod
  def _steepest(outs):
    return max((a - b) / DT for a, b in zip(outs, outs[1:]))

  @pytest.mark.parametrize('descent,rate', [
    (0.8, 0.8), (0.5, 0.5), (0.65, 0.65), (5.0, 0.8), (0.0, 0.5), (-1.0, 0.5), (1, 0.8),
    (None, 0.5), (float('nan'), 0.5), (float('inf'), 0.5), (float('-inf'), 0.5), ('0.8', 0.5), (True, 0.5), ([0.8], 0.5)])
  def test_clamp_and_fallback(self, ph, monkeypatch, descent, rate):
    outs = self._descend(ph, self._clock(ph, monkeypatch), descent=descent)
    assert self._steepest(outs) == pytest.approx(rate, abs=1e-6)

  def test_an_older_daemon_without_the_field(self, ph, monkeypatch):
    assert self._steepest(self._descend(ph, self._clock(ph, monkeypatch))) == pytest.approx(0.5, abs=1e-6)

  def test_the_firm_descent_keeps_the_jerk_limit_and_lands_softly(self, ph, monkeypatch):
    outs = self._descend(ph, self._clock(ph, monkeypatch), n=700, descent=0.8)
    slopes = [(b - a) / DT for a, b in zip([88 / 3.6] + outs, outs)]
    assert all(s <= 1e-9 for s in slopes)
    assert max(abs(b - a) for a, b in zip(slopes, slopes[1:])) <= ph.CEIL_J_DOWN * DT * 1.6      # 1.6: the discrete landing, as at 0.5
    assert outs[-1] == pytest.approx(46 / 3.6, abs=1e-6)

  @pytest.mark.parametrize('loss', ['heartbeat', 'stale'])
  def test_heartbeat_loss_and_stale_state_fall_back(self, ph, monkeypatch, loss):
    """Descending at 0.8 with the output above the seeded set speed; then nobody vouches any more."""
    clk = self._clock(ph, monkeypatch)
    outs = self._descend(ph, clk, n=100, descent=0.8)
    assert outs[-1] > 60 / 3.6 and (outs[-2] - outs[-1]) / DT == pytest.approx(0.8, abs=1e-6)
    v = outs[-1] * 3.6
    if loss == 'heartbeat':
      ph._heartbeat_on, ph._alive_data, ph._alive_t = False, None, None
    else:
      ph._refresh = False
      ph._sl_data_t = clk['t'] - 5.0
    after = self._t(ph, clk, 46, v, n=600)
    assert self._steepest([outs[-1]] + after) <= 0.5 + 1e-6
    assert after[-1] == pytest.approx(46 / 3.6, abs=1e-6)

  def test_no_data_and_manual_do_not_use_an_old_rate(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    outs = self._descend(ph, clk, n=100, descent=0.8)
    ph._sl_data = {'descent': 0.8}                         # no MAX fields: as if speedlimitd were off
    after = self._t(ph, clk, 46, outs[-1] * 3.6, n=200)
    assert self._steepest([outs[-1]] + after) <= 0.5 + 1e-6

  def test_without_a_heartbeat_from_the_start_it_is_gentle(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    ph._sl_data = self._state(80)
    self._t(ph, clk, 100, 88, n=5)
    ph._sl_data = self._state(40, descent=0.8)
    assert self._steepest(self._t(ph, clk, 100, 88, n=200)) == pytest.approx(0.5, abs=1e-6)

  def test_back_to_gentle_in_the_middle_never_steepens_and_never_stops(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    outs = self._descend(ph, clk, n=80, descent=0.8)
    ph._sl_data = self._state(40, descent=0.5)
    after = self._t(ph, clk, 46, 88, n=100)
    slopes = [(a - b) / DT for a, b in zip([outs[-1]] + after, after)]
    assert max(slopes) <= 0.8 + 1e-6 and max(slopes[12:]) <= 0.5 + 1e-6
    assert min(slopes) >= 0.5 - 1e-6

  def test_a_curve_cap_is_still_immediate(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    self._descend(ph, clk, n=40, descent=0.8)
    ph._sl_data = mk_state(50, source=4, safety=True, cap=50)
    assert self._t(ph, clk, 50, 80)[0] == pytest.approx(50 / 3.6, abs=1e-6)

  def test_a_lead_never_overrides_exit(self, ph, monkeypatch):
    clk = self._clock(ph, monkeypatch)
    ph._heartbeat_on = True
    lead = self._sm(lead_present=True, lead_vLead=100 / 3.6)
    ph._sl_data = self._state(40, 'VISION')
    assert self._t(ph, clk, 46, 46, sm=lead, n=40)[-1] == pytest.approx(100 / 3.6)
    ph._sl_data = self._state(40, 'EXIT')
    ph._reset_all()
    ph._gd_ms, ph._prev_out_ms = None, None
    assert self._t(ph, clk, 46, 46, sm=lead, n=40)[-1] == pytest.approx(46 / 3.6)


ph_A_DOWN = 0.5


class TestCurveSpeedEnabledHook:
  """planner.curve_speed_enabled: upstream CurveSpeed is switched off only while speedlimitd
  demonstrably owns curve speed; every other state leaves it on (fail-safe)."""

  @pytest.fixture
  def cs(self, ph, monkeypatch, tmp_path):
    import config
    runtime = tmp_path / 'runtime'
    (runtime / 'speedlimitd' / 'data').mkdir(parents=True)
    monkeypatch.setattr(config, 'PLUGINS_RUNTIME_DIR', str(runtime))
    ph._data_dir = runtime / 'speedlimitd' / 'data'
    clk = {'t': 1000.0}
    monkeypatch.setattr(ph.time, 'monotonic', lambda: clk['t'])
    ph._clk = clk
    monkeypatch.setattr(ph, '_pid_alive', lambda name: ph._alive)
    ph._alive = True
    ph._curve_check_t = None
    ph._sl_data = {'curveCaps': True}
    ph._sl_data_t = clk['t']
    return ph

  def _call(self, cs, enabled=True):
    cs._clk['t'] += 1.5     # past both the param cache age
    cs._sl_data_t = cs._clk['t']   # a fresh speedLimitState every call, unless a test stales it
    return cs.on_curve_speed_enabled(enabled, {})

  def test_toggle_default_on_and_daemon_vouching_neutralises_curve_speed(self, cs):
    assert self._call(cs) is False

  def test_toggle_explicit_on(self, cs):
    (cs._data_dir / 'CurveSpeedEnabled').write_text('1')
    assert self._call(cs) is False

  def test_toggle_off_leaves_curve_speed_on(self, cs):
    (cs._data_dir / 'CurveSpeedEnabled').write_text('0')
    assert self._call(cs) is True

  def test_toggle_flip_applies_within_the_cache_age(self, cs):
    assert self._call(cs) is False
    (cs._data_dir / 'CurveSpeedEnabled').write_text('0')
    assert cs.on_curve_speed_enabled(True, {}) is False   # inside the 1 s cache
    assert self._call(cs) is True

  def test_daemon_not_running_leaves_curve_speed_on(self, cs):
    cs._alive = False
    assert self._call(cs) is True

  def test_no_speed_limit_state_leaves_curve_speed_on(self, cs):
    cs._clk['t'] += 1.5
    cs._sl_data = None
    assert cs.on_curve_speed_enabled(True, {}) is True

  def test_stale_speed_limit_state_leaves_curve_speed_on(self, cs):
    cs._clk['t'] += 1.5
    cs._sl_data_t = cs._clk['t'] - 5.0   # daemon hung: alive but silent for 5 s
    assert cs.on_curve_speed_enabled(True, {}) is True

  def test_daemon_without_the_field_never_vouches(self, cs):
    cs._sl_data = {'confirmed': True}      # an older daemon
    assert self._call(cs) is True
    cs._sl_data = {'curveCaps': 1}         # truthy but not a boolean True
    assert self._call(cs) is True

  def test_daemon_reports_caps_off_leaves_curve_speed_on(self, cs):
    """Toggle just flipped ON but the daemon has not re-read it yet: overlap, never a gap."""
    cs._sl_data = {'curveCaps': False}
    assert self._call(cs) is True

  def test_another_plugins_off_is_passed_through(self, cs):
    (cs._data_dir / 'CurveSpeedEnabled').write_text('0')
    assert self._call(cs, enabled=False) is False

  def test_param_reader_error_leaves_curve_speed_on(self, cs, monkeypatch):
    import config
    def boom(*a, **k):
      raise OSError('disk gone')
    monkeypatch.setattr(config, 'read_plugin_param', boom)
    assert self._call(cs) is True

  def test_hook_never_raises(self, cs, monkeypatch):
    def boom(now):
      raise RuntimeError('broken')
    monkeypatch.setattr(cs, '_curve_owner_active', boom)
    assert cs.on_curve_speed_enabled(True, {}) is True

  def test_sl_data_arrival_time_is_recorded(self, ph, monkeypatch):
    class Sub:
      def drain(self, name):
        return (0, {'curveCaps': True})
      def close(self):
        pass
    monkeypatch.setattr(ph.time, 'monotonic', lambda: 4321.0)
    monkeypatch.setattr('os.path.exists', lambda p: True)
    ph._sl_sub = Sub()
    ph._sl_data_t = None
    ph._orig_get_sl_data()
    assert ph._sl_data == {'curveCaps': True} and ph._sl_data_t == 4321.0


class TestHealthCheck:
  """The daemon is only_onroad: not running is a fault only while deviceState says onroad."""

  @staticmethod
  def _sm(started, seen=True):
    sm = MagicMock()
    sm.seen = {'deviceState': seen}
    sm.__getitem__.side_effect = {'deviceState': MagicMock(started=started)}.__getitem__
    return sm

  @staticmethod
  def _check(ph, monkeypatch, alive, **kwargs):
    monkeypatch.setattr(ph, '_pid_alive', lambda name: alive)
    acc = ph.on_health_check({'other': {'status': 'ok'}}, **kwargs)
    assert acc['other'] == {'status': 'ok'}
    return acc['speedlimitd']

  def test_offroad_dead_is_ok(self, ph, monkeypatch):
    out = self._check(ph, monkeypatch, False, sm=self._sm(started=False))
    assert out == {'status': 'ok', 'process_alive': False}

  def test_onroad_dead_is_a_warning(self, ph, monkeypatch):
    out = self._check(ph, monkeypatch, False, sm=self._sm(started=True))
    assert out == {'status': 'warning', 'process_alive': False,
                   'warnings': ['speedlimitd process not running']}

  def test_onroad_alive_is_ok(self, ph, monkeypatch):
    out = self._check(ph, monkeypatch, True, sm=self._sm(started=True))
    assert out == {'status': 'ok', 'process_alive': True}

  def test_no_sm_is_ok(self, ph, monkeypatch):
    assert self._check(ph, monkeypatch, False) == {'status': 'ok', 'process_alive': False}

  def test_device_state_not_seen_is_ok(self, ph, monkeypatch):
    out = self._check(ph, monkeypatch, False, sm=self._sm(started=True, seen=False))
    assert out == {'status': 'ok', 'process_alive': False}
