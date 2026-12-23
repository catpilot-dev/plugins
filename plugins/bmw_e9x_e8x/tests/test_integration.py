"""Integration tests — require full openpilot environment (C3 or catpilot checkout).

Run with: python -m pytest plugins/bmw_e9x_e8x/tests/test_integration.py -v
Skip reason: 'opendbc.car not available' when running standalone.

The TestBmwUpstream class builds the upstream test_car_interfaces.py per-platform
fuzzy test (``_make_car_test``) for BMW, so any assertions upstream adds in future
releases are automatically picked up without modifying this file.
"""
import os
import sys
import pytest

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

try:
  from opendbc.car import structs
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.values import PLATFORMS
  HAS_OPENPILOT = True
except ImportError:
  HAS_OPENPILOT = False

pytestmark = pytest.mark.skipif(not HAS_OPENPILOT, reason="opendbc.car not available")

BMW_PLATFORMS = ['BMW_E82', 'BMW_E90']


# ============================================================
# Fixtures
# ============================================================

def _purge_plugin_modules():
  """Forget every cached copy of the plugin's modules.

  The other BMW suites import `register` / `bmw.*` under mocked opendbc and leave them cached in
  sys.modules; reloading such a copy here would write mock-built FW query configs into the REAL
  opendbc registries and break upstream's own fuzz test. Purge before (so the integration tests
  import against real opendbc) and after (so the mock-based suites that follow re-import under
  their own mocks, not against these real-opendbc copies)."""
  for name in list(sys.modules):
    if name == 'register' or name == 'bmw' or name.startswith('bmw.'):
      del sys.modules[name]


@pytest.fixture(scope="module", autouse=True)
def register_bmw():
  """Inject BMW into opendbc before any tests run."""
  if _PLUGIN_DIR not in sys.path:
    sys.path.insert(0, _PLUGIN_DIR)
  _purge_plugin_modules()
  import register  # runs _register_interfaces() against real opendbc
  yield register
  _purge_plugin_modules()


# ============================================================
# Upstream CarInterface tests — delegated, not copied
# ============================================================

class TestBmwUpstream:
  """Run upstream test_car_interfaces assertions for BMW platforms.

  Instead of duplicating the assertion block, we build the upstream test body
  for the BMW platform and call it directly. This means any new checks upstream adds are automatically
  applied to BMW without modifying this file.
  """

  @staticmethod
  def _get_upstream_test_fn(car_name):
    # opendbc 66b40028 (openpilot v1.0) replaced hypothesis with opendbc.testing:
    # test_car_interfaces.py builds one fuzzy test per platform at import time via
    # _make_car_test(car_name), before any plugin registers BMW, so build ours here.
    from opendbc.car.tests.test_car_interfaces import _make_car_test
    return _make_car_test(car_name)

  @pytest.mark.parametrize("car_name", BMW_PLATFORMS)
  def test_car_interfaces(self, car_name):
    """Delegate to upstream test_car_interfaces with fuzzy inputs (incl. radar update)."""
    from opendbc.car.tests.test_car_interfaces import TestCarInterfaces
    upstream_fn = self._get_upstream_test_fn(car_name)
    # fuzzy_test keys its seed on args[0].id(), so it needs a real TestCase instance
    upstream_fn(TestCarInterfaces('test_interface_attrs'))


# ============================================================
# BMW platform registration checks
# ============================================================

class TestBmwPlatformRegistration:
  """Verify BMW is properly integrated into opendbc globals."""

  def test_platforms_registered(self):
    for name in BMW_PLATFORMS:
      assert name in PLATFORMS, f"{name} not in PLATFORMS"

  def test_interfaces_registered(self):
    for name in BMW_PLATFORMS:
      assert name in interfaces, f"{name} not in interfaces"

  def test_torque_params_available(self):
    from opendbc.car.interfaces import get_torque_params
    params = get_torque_params()
    for name in BMW_PLATFORMS:
      assert name in params, f"{name} not in torque params"
      assert params[name]['LAT_ACCEL_FACTOR'] > 0

  def test_fingerprints_registered(self):
    from opendbc.car.fingerprints import _FINGERPRINTS
    for name in BMW_PLATFORMS:
      assert name in _FINGERPRINTS, f"{name} not in _FINGERPRINTS"

  def test_fw_versions_registered(self):
    from opendbc.car.fingerprints import FW_VERSIONS
    for name in BMW_PLATFORMS:
      assert name in FW_VERSIONS, f"{name} not in FW_VERSIONS"

  def test_fw_query_config_registered(self):
    from opendbc.car.fw_versions import FW_QUERY_CONFIGS
    assert 'bmw' in FW_QUERY_CONFIGS

  def test_model_to_brand_mapping(self):
    from opendbc.car.fw_versions import MODEL_TO_BRAND
    for name in BMW_PLATFORMS:
      assert MODEL_TO_BRAND.get(name) == 'bmw'


# ============================================================
# BMW-specific checks (analogous to test_toyota.py)
# ============================================================

class TestBmwSpecific:

  @pytest.mark.parametrize("car_name", BMW_PLATFORMS)
  def test_safety_config(self, car_name):
    """BMW must use SafetyModel.bmw."""
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, {i: {} for i in range(7)}, [],
                                 alpha_long=False, is_release=False, docs=False)
    cp = CP.as_reader()
    assert len(cp.safetyConfigs) >= 1
    assert cp.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.bmw

  @pytest.mark.parametrize("car_name", BMW_PLATFORMS)
  def test_brand_is_bmw(self, car_name):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, {i: {} for i in range(7)}, [],
                                 alpha_long=False, is_release=False, docs=False)
    assert CP.as_reader().brand == "bmw"

  @pytest.mark.parametrize("car_name", BMW_PLATFORMS)
  def test_longitudinal_control_enabled(self, car_name):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, {i: {} for i in range(7)}, [],
                                 alpha_long=False, is_release=False, docs=False)
    cp = CP.as_reader()
    assert cp.openpilotLongitudinalControl is True
    assert cp.radarUnavailable is True

  @pytest.mark.parametrize("car_name", BMW_PLATFORMS)
  def test_dbc_paths_resolve(self, car_name):
    """All DBC files referenced in platform config must exist on disk."""
    from bmw.values import DBC
    dbc_dict = DBC[car_name]
    for bus, path in dbc_dict.items():
      assert os.path.isfile(path), f"DBC file missing for bus {bus}: {path}"

  def test_vin_fuzzy_match_e90(self):
    from bmw.values import match_fw_to_car_fuzzy
    from opendbc.car.fingerprints import FW_VERSIONS
    result = match_fw_to_car_fuzzy({}, 'LBVPH18059SC20723', FW_VERSIONS)
    assert result == {'BMW_E90'}

  def test_vin_fuzzy_match_e82(self):
    from bmw.values import match_fw_to_car_fuzzy
    from opendbc.car.fingerprints import FW_VERSIONS
    result = match_fw_to_car_fuzzy({}, 'WBAUF1C50BVM12345', FW_VERSIONS)
    assert result == {'BMW_E82'}

  def test_vin_unknown_returns_empty(self):
    from bmw.values import match_fw_to_car_fuzzy
    from opendbc.car.fingerprints import FW_VERSIONS
    result = match_fw_to_car_fuzzy({}, 'WBAXX1C50BVM12345', FW_VERSIONS)
    assert result == set()


# ============================================================
# Turn signal: raw 0x1F6 frames -> DBC -> carState
# ============================================================

IDLE_LEFT, IDLE_RIGHT, LEFT, RIGHT, NONE = '91f2', 'a1f2', '91f1', 'a1f1', '80f0'  # as logged on the E90
FLASH_TICKS = 64  # 0.64 s between two frames of a signal, in 10 ms card cycles


class TestBlinkerDecoding:
  """The three-flash minimum of Auto Lane Change is 0.64 s here (the first frame of a signal shows no blinker) plus
  the 1.28 s in auto_lane_change.py: if that frame showed one, the change would start after two flashes. On the logged
  frames TurnSignalActive and TurnSignalIdle each hide it alone; these tests fail when neither does."""

  @pytest.fixture(params=BMW_PLATFORMS)
  def feed(self, request):
    """feed(tick, hex) -> carState after one 10 ms card cycle, with that 0x1F6 frame (None: no frame)."""
    from opendbc.car.can_definitions import CanData
    CarInterface = interfaces[request.param]
    CP = CarInterface.get_params(request.param, {i: {} for i in range(7)}, [], alpha_long=False, is_release=False, docs=False)
    CI = CarInterface(CP)
    return lambda tick, frame: CI.update([(int((tick + 1) * 1e7), [CanData(0x1F6, bytes.fromhex(frame), 0)] if frame else [])])

  def test_idle_first_frame_shows_no_blinker(self, feed):
    want = [(IDLE_LEFT, (False, False)), (LEFT, (True, False)), (NONE, (False, False)),
            (IDLE_RIGHT, (False, False)), (RIGHT, (False, True)), (NONE, (False, False))]
    got = []
    for i, (frame, _) in enumerate(want):
      cs = feed(i * FLASH_TICKS, frame)
      got.append((frame, (cs.leftBlinker, cs.rightBlinker)))
    assert got == want

  @pytest.mark.parametrize('idle,on', [(IDLE_LEFT, LEFT), (IDLE_RIGHT, RIGHT)], ids=['left', 'right'])
  @pytest.mark.parametrize('phase', range(5))
  def test_auto_lane_change_waits_for_the_end_of_the_third_flash(self, feed, idle, on, phase):
    """A flick of five flashes; modeld samples carState every 5 cycles, at each possible phase."""
    from auto_lane_change import AutoLaneChange
    auto = AutoLaneChange()
    frames = {0: idle, 5 * FLASH_TICKS: NONE} | {i * FLASH_TICKS: on for i in range(1, 5)}
    starts = []
    for tick in range(-20, 6 * FLASH_TICKS):  # 0 = the first frame of the flick
      cs = feed(tick + 20, frames.get(tick))
      if tick % 5 == phase and auto.update(True, cs.leftBlinker, cs.rightBlinker, 80 / 3.6, False, True):
        starts.append(tick)
    assert len(starts) == 1
    assert 3 * FLASH_TICKS <= starts[0] <= 3 * FLASH_TICKS + 10, f'started {starts[0] / 100:.2f} s after the first flash began'
