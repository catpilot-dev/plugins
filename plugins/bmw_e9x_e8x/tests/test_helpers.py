"""Shared mock helpers for BMW plugin tests.

Provides opendbc and cereal stubs so tests run without openpilot installed.
Key: @dataclass subclasses need REAL base classes (not MagicMock) because
the dataclass decorator iterates __mro__ which MagicMock doesn't support.
"""
import os
import sys
from dataclasses import dataclass
from enum import Enum, IntEnum
from unittest.mock import MagicMock

# bmw.latcontroller does `from config import read_plugin_param` inside
# on_lat_controller_init (function scope, review fix Important 2 — every
# other config.read_plugin_param consumer in this repo imports it at call
# time, not module scope, so a missing config.py just defaults the param off
# instead of failing the whole hook module's import) — on device the shared
# plugins/ dir (config.py, services.py, ...) is already on sys.path;
# replicate that here or the import raises ModuleNotFoundError the first
# time a test constructs a controller (and tests that monkeypatch
# config.read_plugin_param need the real `config` module importable at all).
# Lives here (not in test_latcontroller.py) because both test_latcontroller.py
# AND test_hooks.py import bmw.latcontroller, and both already import this
# module — a fix that lived in only one of them left the other broken when
# run in isolation (review fix, Minor 10). Same fix, same reason, as
# speedlimitd/tests/test_speedlimitd.py's _PLUGINS_DIR insert.
_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)
_PLUGINS_DIR = os.path.dirname(_PLUGIN_DIR)
if _PLUGINS_DIR not in sys.path:
  sys.path.insert(0, _PLUGINS_DIR)


# ============================================================
# opendbc stubs — real classes for @dataclass inheritance
# ============================================================

@dataclass
class CarSpecs:
  wheelbase: float = 0.0
  steerRatio: float = 0.0
  tireStiffnessFactor: float = 0.0


@dataclass
class CarDocs:
  make_model_years: str = ""
  package: str = ""
  footnotes: list = None
  car_parts: object = None
  def init_make(self, CP): pass


class CarFootnote:
  def __init__(self, text, column): self.text = text; self.column = column


class Column:
  FSR_STEERING = 'fsr_steering'
  FSR_LONGITUDINAL = 'fsr_longitudinal'
  PACKAGE = 'package'
  AUTO_RESUME = 'auto_resume'
  HARDWARE = 'hardware'


class CarHarness(Enum):
  custom = 'custom'


class CarParts:
  @staticmethod
  def common(harnesses): return harnesses


class Bus:
  pt = 0; chassis = 1; body = 2; alt = 3


class Platforms(Enum):
  @classmethod
  def create_dbc_map(cls): return {}


@dataclass
class PlatformConfig:
  car_docs: list = None
  specs: object = None
  dbc_dict: dict = None
  def __init__(self, car_docs=None, specs=None, **kw):
    self.car_docs = car_docs; self.specs = specs; self.dbc_dict = kw.get('dbc_dict', {})


class DbcDict(dict): pass


# ============================================================
# cereal stubs — lane change / desire enums
# ============================================================

class LaneChangeState(IntEnum):
  off = 0
  preLaneChange = 1
  laneChangeStarting = 2
  laneChangeFinishing = 3


class LaneChangeDirection(IntEnum):
  none = 0
  left = 1
  right = 2


class Desire(IntEnum):
  none = 0
  laneChangeLeft = 1
  laneChangeRight = 2


# ============================================================
# Module patching helpers
# ============================================================

def make_opendbc_mocks() -> dict:
  """Build a dict of module_name → mock/stub for opendbc packages."""
  mods = {}
  for mod in [
    'opendbc', 'opendbc.car', 'opendbc.car.structs', 'opendbc.car.docs_definitions',
    'opendbc.car.common', 'opendbc.car.common.conversions', 'opendbc.car.fw_query_definitions',
    'opendbc.car.interfaces', 'opendbc.car.lateral', 'opendbc.car.fingerprints',
    'opendbc.car.fw_versions', 'opendbc.car.values', 'opendbc.car.car_helpers',
    'opendbc.can',
  ]:
    mods[mod] = MagicMock()

  # car_helpers.interfaces must be a real dict for monkey-patching
  mods['opendbc.car.car_helpers'].interfaces = {}

  # ISO comfort ceilings as real floats (not MagicMock). latcontroller.py no
  # longer imports these — the ISO accel/jerk cancel guard was removed
  # 2026-07-28 (a_y is bounded at the system level by speedlimitd) — but other
  # opendbc.car.lateral consumers may read them, so keep realistic stubs.
  mods['opendbc.car.lateral'].ISO_LATERAL_ACCEL = 3.0
  mods['opendbc.car.lateral'].ISO_LATERAL_JERK = 5.0

  # Wire up real classes for dataclass-inheriting code
  mods['opendbc.car'].Bus = Bus
  mods['opendbc.car'].Platforms = Platforms
  mods['opendbc.car'].CarSpecs = CarSpecs
  mods['opendbc.car'].PlatformConfig = PlatformConfig
  mods['opendbc.car'].DbcDict = DbcDict
  mods['opendbc.car.common.conversions'].Conversions.LB_TO_KG = 0.453592
  mods['opendbc.car.docs_definitions'].CarDocs = CarDocs
  mods['opendbc.car.docs_definitions'].CarFootnote = CarFootnote
  mods['opendbc.car.docs_definitions'].CarHarness = CarHarness
  mods['opendbc.car.docs_definitions'].CarParts = CarParts
  mods['opendbc.car.docs_definitions'].Column = Column

  return mods


def make_cereal_mocks() -> dict:
  """Build a dict of module_name → mock/stub for cereal packages."""
  log_mock = MagicMock()
  log_mock.LaneChangeState = LaneChangeState
  log_mock.LaneChangeDirection = LaneChangeDirection
  log_mock.Desire = Desire

  cereal_mock = MagicMock()
  cereal_mock.log = log_mock
  messaging_mock = MagicMock()
  cereal_mock.messaging = messaging_mock   # `from openpilot.cereal import messaging` reads the attribute

  return {
    'openpilot.cereal': cereal_mock,
    'openpilot.cereal.log': log_mock,
    'openpilot.cereal.messaging': messaging_mock,
  }


def install_all_mocks(monkeypatch):
  """Install both opendbc and cereal mocks into sys.modules."""
  for mod_name, mod_mock in make_opendbc_mocks().items():
    monkeypatch.setitem(__import__('sys').modules, mod_name, mod_mock)
  # 0.11.2: cereal lives under the openpilot package. The parent must
  # resolve, and its `cereal` attribute must BE the installed mock:
  # `import openpilot.cereal.messaging as m` binds by attribute walk, so a
  # MagicMock parent left by another suite would hand out a different object.
  sys_modules = __import__('sys').modules
  if 'openpilot' not in sys_modules:
    _pkg = __import__('types').ModuleType('openpilot'); _pkg.__path__ = []   # empty namespace: only the mocked submodules resolve
    monkeypatch.setitem(sys_modules, 'openpilot', _pkg)
  cereal_mocks = make_cereal_mocks()
  for mod_name, mod_mock in cereal_mocks.items():
    monkeypatch.setitem(sys_modules, mod_name, mod_mock)
  monkeypatch.setattr(sys_modules['openpilot'], 'cereal', cereal_mocks['openpilot.cereal'], raising=False)


# ============================================================
# CarController scaffolding
# ============================================================
# bmw.carcontroller is the one module whose behaviour is a *state machine over
# time* (the 0x194 counter-overwrite burst), so unlike the rest of the suite it
# has to be exercised by really constructing the controller and stepping it,
# not by re-implementing the rule in the test. That needs a handful of real
# stubs rather than MagicMocks: a MagicMock base class swallows the instance
# attributes __init__ sets, and MagicMock conversion factors poison the speed
# arithmetic.

class CarControllerBase:
  """Real stand-in — CarController.__init__ calls super().__init__ and the
  subclass then sets instance attributes that a MagicMock base would shadow."""
  def __init__(self, dbc_name, CP):
    self.CP = CP
    self.frame = 0


class StalkCANPacker:
  """Packs CruiseControlStalk (0x194) to the real DBC layout so tests can read
  the counter straight off the emitted frame. Only 0x194 is needed — the
  StepperServoCAN path is off unless BmwFlags.STEPPER_SERVO_CAN is set."""
  _ACTION_BIT = {'plus1': 0, 'plus5': 1, 'minus1': 2, 'minus5': 3,
                 'cancel': 4, 'resume': 6, 'cancel_lever_up': 7}

  def __init__(self, dbc_name): pass

  def make_can_msg(self, name, bus, values):
    assert name == 'CruiseControlStalk', f"unexpected message {name}"
    actions = 0
    for key, bit in self._ACTION_BIT.items():
      if values.get(key):
        actions |= 1 << bit
    dat = bytes([
      values.get('Checksum_0x194', 0) & 0xFF,
      ((values.get('requests_0xF', 0) & 0xF) << 4) | (values.get('Counter_0x194', 0) & 0xF),
      actions,
      values.get('setMe_0xFC', 0) & 0xFF,
    ])
    return (404, dat, bus)


def apply_dist_to_meas_limits(val, val_last, val_meas, STEER_DELTA_UP, STEER_DELTA_DOWN, STEER_ERROR_MAX, STEER_MAX):
  """Verbatim port of opendbc.car.lateral.apply_dist_to_meas_limits (pinned
  b3bd79a6) so the servo torque path can be stepped for real: clamp to the
  measurement band, then slow any increase in magnitude to STEER_DELTA_UP."""
  clip = lambda x, lo, hi: min(max(x, lo), hi)
  max_lim = min(max(val_meas + STEER_ERROR_MAX, STEER_ERROR_MAX), STEER_MAX)
  min_lim = max(min(val_meas - STEER_ERROR_MAX, -STEER_ERROR_MAX), -STEER_MAX)
  val = clip(val, min_lim, max_lim)
  if val_last > 0:
    val = clip(val, max(val_last - STEER_DELTA_DOWN, -STEER_DELTA_UP), val_last + STEER_DELTA_UP)
  else:
    val = clip(val, val_last - STEER_DELTA_UP, min(val_last + STEER_DELTA_DOWN, STEER_DELTA_UP))
  return float(val)


def make_carcontroller_mocks() -> dict:
  """make_opendbc_mocks() plus the real stubs bmw.carcontroller needs."""
  mods = make_opendbc_mocks()
  mods['opendbc.car.interfaces'].CarControllerBase = CarControllerBase
  mods['opendbc.car.lateral'].apply_dist_to_meas_limits = apply_dist_to_meas_limits
  mods['opendbc.car'].DT_CTRL = 0.01
  conv = mods['opendbc.car.common.conversions'].Conversions
  conv.MS_TO_KPH = 3.6
  conv.MS_TO_MPH = 2.23694
  conv.KPH_TO_MS = 1 / 3.6
  conv.MPH_TO_MS = 0.44704
  mods['opendbc.can'].CANPacker = StalkCANPacker
  return mods


class _Bag:
  """Attribute bag for CarState/CarControl stand-ins."""
  def __init__(self, **kw): self.__dict__.update(kw)


def make_stalk_carstate(szl_counter, v_ego=24.0, setpoint=24.5, human_pressing=False,
                       dcc_enabled=True, available=True, v_cruise=None):
  # vCruise is the driver's set speed in km/h (card.py: v_cruise_helper
  # .v_cruise_kph), not m/s like the rest of these. Defaults to the setpoint,
  # i.e. nothing borrowed yet.
  out = _Bag(vEgo=v_ego, vEgoCluster=v_ego, gasPressed=False, brakePressed=False,
             steeringTorqueEps=0.0,
             vCruise=setpoint * 3.6 if v_cruise is None else v_cruise,
             cruiseState=_Bag(enabled=dcc_enabled, available=available,
                              speed=setpoint, speedCluster=setpoint))
  return _Bag(out=out, is_metric=True, cruise_stalk_counter=szl_counter,
              cruise_stalk_resume=human_pressing, cruise_stalk_cancel=False,
              cruise_stalk_speed=0, servo_soft_off=False)


def make_stalk_carcontrol(accel, v_target, enabled=True):
  return _Bag(enabled=enabled, latActive=False,
              actuators=_Bag(speed=v_target, accel=accel,
                             as_builder=lambda: _Bag(speed=0.0, torque=0.0,
                                                     torqueOutputCan=0.0)))


# ============================================================
# CarState scaffolding
# ============================================================
# bmw.carstate.update() is stepped for real in the stalk tests, so the pieces it
# builds on need real stand-ins (a MagicMock base class would turn CarState
# itself into a MagicMock): the base class, a ButtonEvent/CarState struct, and
# opendbc's create_button_events (verbatim logic, bool/int states only).

class CarStateBase:
  def __init__(self, CP):
    self.CP = CP
    self.out = _Bag(cruiseState=_Bag(enabled=False), vEgo=0.0)

  def update_speed_kf(self, v_ego_raw):
    return v_ego_raw, 0.0

  def parse_gear_shifter(self, gear):
    return gear


class _ButtonType:
  accelCruise = 'accelCruise'
  decelCruise = 'decelCruise'
  cancel = 'cancel'
  altButton2 = 'altButton2'
  resumeCruise = 'resumeCruise'
  gapAdjustCruise = 'gapAdjustCruise'
  unknown = 'unknown'


@dataclass
class ButtonEvent:
  pressed: bool = False
  type: str = 'unknown'
  Type = _ButtonType


def _car_state_struct():
  return _Bag(cruiseState=_Bag(enabled=False, speed=0.0, speedCluster=0.0, available=False,
                               nonAdaptive=False), buttonEvents=[])


def create_button_events(cur_btn, prev_btn, buttons_dict, unpressed_btn=0):
  """opendbc.car.create_button_events: a release for the previous button, then a press for the new one."""
  events = []
  if cur_btn == prev_btn:
    return events
  if prev_btn != unpressed_btn:
    events.append(ButtonEvent(pressed=False, type=buttons_dict.get(prev_btn, 'unknown')))
  if cur_btn != unpressed_btn:
    events.append(ButtonEvent(pressed=True, type=buttons_dict.get(cur_btn, 'unknown')))
  return events


def make_carstate_mocks() -> dict:
  mods = make_carcontroller_mocks()
  mods['opendbc.car.interfaces'].CarStateBase = CarStateBase
  mods['opendbc.car'].create_button_events = create_button_events
  structs = mods['opendbc.car'].structs = mods['opendbc.car.structs']
  structs.CarState = _car_state_struct
  structs.CarState.ButtonEvent = ButtonEvent
  mods['opendbc.car.common.conversions'].Conversions.DEG_TO_RAD = 0.017453292519943295
  return mods


class FakeVL(dict):
  """parser.vl: any message/signal reads 0 until set."""
  def __missing__(self, msg):
    self[msg] = _ZeroSignals()
    return self[msg]


class _ZeroSignals(dict):
  def __missing__(self, sig):
    return 0
