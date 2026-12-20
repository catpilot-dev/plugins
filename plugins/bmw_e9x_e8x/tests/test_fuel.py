"""Fuel consumption: FuelMeter (IJV_FU counter), the DBC scale, and the carstate bmw_fuel publish."""
import importlib
import os
import re
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

from test_helpers import make_carstate_mocks, make_cereal_mocks, FakeVL


REAL_DBC = os.path.join(_PLUGIN_DIR, 'dbc', 'bmw_e9x_e8x.dbc')


def _meter(factor=1.0):
  from bmw.fuel import FuelMeter
  return FuelMeter(factor)


def _feed(m, frames=21, dt=0.1, step=100, start=0, t0=0.0):
  """frames 0.1 s apart, +step counts each; returns the last frame time."""
  t = t0
  for i in range(frames):
    t = t0 + i * dt
    m.add(t, (start + i * step) & 0xFFFF)
  return t


class TestFuelMeter:
  def test_rate_lph(self):
    m = _meter()
    t = _feed(m)
    p = m.payload(0.0, t)
    assert p['lph'] == pytest.approx(3.6)
    assert p['l100'] is None

  def test_l100(self):
    m = _meter()
    t = _feed(m)
    p = m.payload(25.0, t)
    assert p['l100'] == pytest.approx(3.6 / 90 * 100)

  def test_below_5kmh_no_l100(self):
    m = _meter()
    t = _feed(m)
    assert m.payload(5 / 3.6 - 0.01, t)['l100'] is None
    assert m.payload(5 / 3.6 + 0.01, t)['l100'] is not None

  def test_wrap(self):
    m = _meter()
    m.add(0.0, 65530)
    m.add(0.1, 4)
    assert m.payload(10.0, 0.1)['drive_l'] == pytest.approx(10e-6)

  def test_gap_reseeds(self):
    m = _meter()
    t = _feed(m, frames=11)          # 10 deltas of 100 counts = 1000 counts
    m.add(t + 2.0, 6100)             # > 1 s later: re-seed, no delta
    m.add(t + 2.1, 6100)
    assert m.payload(10.0, t + 2.1)['drive_l'] == pytest.approx(1000e-6)

  def test_flat_counter_is_zero(self):
    m = _meter()
    t = _feed(m, step=0, start=1234)
    p = m.payload(20.0, t)
    assert p['lph'] == 0.0
    assert p['l100'] == 0.0

  def test_no_data_none(self):
    m = _meter()
    assert m.payload(10.0, 0.0) is None
    m.add(0.0, 5)
    assert m.payload(10.0, 0.0) is None

  def test_frozen_source_none(self):
    m = _meter()
    t = _feed(m)
    assert m.payload(10.0, t + 0.9) is not None
    assert m.payload(10.0, t + 1.1) is None

  def test_wrap_non_integer_factor(self):
    m = _meter(0.96)                     # physical uL = raw count * 0.96
    m.add(0.0, 65530 * 0.96)
    m.add(0.1, 4 * 0.96)
    assert m.payload(10.0, 0.1)['drive_l'] == pytest.approx(10 * 0.96e-6)

  def test_rate_scales_with_factor(self):
    m = _meter(0.96)
    for i in range(21):
      m.add(i * 0.1, ((i * 100) & 0xFFFF) * 0.96)
    assert m.payload(0.0, 2.0)['lph'] == pytest.approx(3.6 * 0.96)

  def test_rate_follows_the_window(self):
    m = _meter()
    t = _feed(m, frames=21, step=100)                   # 2 s at 100 counts / frame
    t = _feed(m, frames=11, step=200, start=2000, t0=t + 0.1)  # then 1 s at 200
    assert m.payload(0.0, t)['lph'] == pytest.approx(7.2, rel=0.05)


def test_dbc_ijv_fu_raw_counter():
  text = open(os.path.join(_PLUGIN_DIR, 'dbc', 'bmw_e9x_e8x.dbc')).read()
  lines = [ln for ln in text.splitlines() if re.search(r'\bIJV_FU\b', ln)]
  assert len(lines) == 1
  assert '32|16@1+' in lines[0]
  assert '(1,0) [0|65535] "uL"' in lines[0]


def _dbc_with_factor(tmp_path, factor):
  text = open(REAL_DBC).read().replace('SG_ IJV_FU : 32|16@1+ (1,0)', f'SG_ IJV_FU : 32|16@1+ ({factor},0)')
  path = tmp_path / 'fuel_test.dbc'
  path.write_text(text)
  return str(path)


class TestFactorFromDbc:
  def test_real_dbc_factor_is_one(self):
    from bmw.fuel import read_ul_per_count
    assert read_ul_per_count(REAL_DBC) == 1.0

  def test_factor_read_from_dbc(self, tmp_path):
    from bmw.fuel import read_ul_per_count
    assert read_ul_per_count(_dbc_with_factor(tmp_path, 0.96)) == 0.96

  def test_missing_or_bad_dbc_gives_none(self, tmp_path):
    from bmw.fuel import read_ul_per_count
    assert read_ul_per_count(str(tmp_path / 'nope.dbc')) is None
    empty = tmp_path / 'e.dbc'
    empty.write_text('BO_ 464 EngineData: 8 DME\n')
    assert read_ul_per_count(str(empty)) is None
    assert read_ul_per_count(_dbc_with_factor(tmp_path, 0)) is None


# --- carstate wiring ---------------------------------------------------------

class _FakeVL(FakeVL):
  """vl that records which messages were touched (the real parser registers them on first access)."""
  def __init__(self, touched):
    super().__init__()
    self._touched = touched

  def __missing__(self, msg):
    self._touched.add(msg)
    return super().__missing__(msg)


class _FakeParser:
  """Mimics CANParser: vl_all is a plain dict holding only touched messages, each signal a fresh list
  of floats for the current update; an untouched message raises KeyError."""
  def __init__(self):
    self._touched = set()
    self.vl = _FakeVL(self._touched)
    self.frames = {}   # {(msg, sig): [raw values this update]}

  @property
  def vl_all(self):
    out = {}
    for msg in self._touched:
      out[msg] = {}
    for (msg, sig), vals in self.frames.items():
      if msg in out:
        out[msg][sig] = [float(v) for v in vals]
    return out


class _Rig:
  def __init__(self, monkeypatch, dbc=REAL_DBC, factor=1.0):
    self.factor = factor
    for name, mod in make_carstate_mocks().items():
      monkeypatch.setitem(sys.modules, name, mod)
    for name, mod in make_cereal_mocks().items():
      monkeypatch.setitem(sys.modules, name, mod)
    self.sent = []
    sent = self.sent

    class FakePub:
      def __init__(self, topic):
        self.topic = topic

      def send(self, payload):
        sent.append((self.topic, dict(payload)))

    bus = ModuleType('openpilot.selfdrive.plugins.plugin_bus')
    bus.PluginPub = FakePub
    monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.plugins.plugin_bus', bus)

    import bmw.carstate as mod
    importlib.reload(mod)
    monkeypatch.setattr(mod, 'DBC', {'E90': {'pt': dbc}})
    monkeypatch.setattr(mod, 'toggle_speed_limit_confirm', lambda: None)
    self.clock = [100.0]
    monkeypatch.setattr(mod, 'time', SimpleNamespace(monotonic=lambda: self.clock[0]))
    from bmw.values import BmwFlags
    CP = MagicMock()
    CP.carFingerprint = 'E90'
    CP.flags = BmwFlags.DYNAMIC_CRUISE_CONTROL
    CP.minEnableSpeed = 30 / 3.6
    self.cs = mod.CarState(CP)
    self.cs.is_metric = True

  def step(self, counters, speed_kmh=0.0, dt=0.01):
    """One update; `counters` = the IJV_FU values of the frames received this update."""
    self.clock[0] += dt
    pt, f, aux = _FakeParser(), _FakeParser(), _FakeParser()
    pt.vl['Speed']['VehicleSpeed'] = speed_kmh
    pt.frames[('EngineData', 'IJV_FU')] = [c * self.factor for c in counters]
    return self.cs.update({0: pt, 2: f, 3: aux})

  def topic(self, name):
    return [p for t, p in self.sent if t == name]


@pytest.fixture
def rig(monkeypatch):
  return _Rig(monkeypatch)


class TestCarstateFuelPublish:
  def test_carstate_publishes_bmw_fuel(self, rig):
    counter = 0
    for i in range(300):                 # 3 s of 100 Hz updates, a 0x1D0 frame every 10th
      frames = []
      if i % 10 == 0:
        frames = [counter]
        counter += 100
      rig.step(frames, speed_kmh=90.0)
    fuel = rig.topic('bmw_fuel')
    assert len(fuel) >= 4                # 2 Hz
    last = fuel[-1]
    assert set(last) == {'lph', 'l100', 'drive_l'}
    assert last['lph'] == pytest.approx(3.6, rel=0.02)
    assert last['l100'] == pytest.approx(3.6 / 90 * 100, rel=0.02)
    assert last['drive_l'] > 0

  def test_publish_rate_is_two_hz(self, rig):
    counter = 0
    for i in range(300):
      frames = []
      if i % 10 == 0:
        frames = [counter]
        counter += 100
      rig.step(frames, speed_kmh=90.0)
    assert 4 <= len(rig.topic('bmw_fuel')) <= 7

  def test_multiple_frames_in_one_update_and_wrap(self, rig):
    rig.step([65500.0, 65530.0])
    rig.step([4.0, 40.0])
    rig.step([])
    drive = rig.cs._fuel.payload(10.0, rig.clock[0])['drive_l']
    assert drive == pytest.approx(((40 - 65500) % 65536) * 1e-6)

  def test_carstate_uses_the_dbc_factor(self, monkeypatch, tmp_path):
    r = _Rig(monkeypatch, dbc=_dbc_with_factor(tmp_path, 0.96), factor=0.96)
    r.step([65530])
    r.step([4])                          # wrap, 10 counts of 0.96 uL
    r.step([])
    assert r.cs._fuel.payload(10.0, r.clock[0])['drive_l'] == pytest.approx(10 * 0.96e-6)

  def test_unreadable_dbc_means_no_fuel_but_a_working_update(self, monkeypatch, tmp_path):
    r = _Rig(monkeypatch, dbc=str(tmp_path / 'missing.dbc'))
    for i in range(300):
      r.step([i * 100] if i % 10 == 0 else [], speed_kmh=90.0)
    assert r.topic('bmw_fuel') == []
    assert r.topic('bmw_temps')

  def test_bmw_temps_unchanged(self, rig):
    rig.step([1])
    temps = rig.topic('bmw_temps')
    assert temps and 'oil' in temps[0] and 'coolant' in temps[0]

  def test_no_fuel_publish_without_frames(self, rig):
    for _ in range(300):
      rig.step([])
    assert rig.topic('bmw_fuel') == []

  def test_update_survives_missing_vl_all(self, rig, monkeypatch):
    """A parser without vl_all data must not break the update."""
    pt = SimpleNamespace(vl=FakeVL(), vl_all={})
    ret = rig.cs.update({0: pt, 2: SimpleNamespace(vl=FakeVL()), 3: SimpleNamespace(vl=FakeVL())})
    assert ret is not None
