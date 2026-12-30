"""boot_patch.sh against a copy of the catpilot rebase/v1.0 tree (the sibling checkout).

Runs the real script in tree-only mode (C3_COMPAT_FORCE=1, C3_COMPAT_TREE_ONLY=1) on a scratch copy of
the files it patches, with a recording `sudo`: every patch must apply, a second pass must change nothing,
a missing anchor must warn and leave its file byte-identical, the patched Python must compile and the
patched C++ must pass a syntax check. Nothing touches the device paths (the fake sudo log must stay empty).
Skipped when the sibling catpilot checkout is not on openpilot 1.0.
"""
import ast
import hashlib
import os
import py_compile
import shutil
import stat
import subprocess
import sys
from pathlib import Path

import pytest

PLUGIN = Path(__file__).resolve().parents[1]
REPO = PLUGIN.parents[1]
CAT = REPO.parent / 'catpilot'
BOOT = PLUGIN / 'boot_patch.sh'
VERSION_H = CAT / 'openpilot' / 'common' / 'version.h'

if not VERSION_H.is_file() or '"1.0' not in VERSION_H.read_text():
  pytest.skip('sibling catpilot checkout on openpilot 1.0 not found', allow_module_level=True)

# what boot_patch.sh reads or patches, relative to the tree root (sources only: no build products)
TREE_DIRS = ['openpilot/selfdrive/pandad', 'openpilot/system/camerad', 'openpilot/system/loggerd',
             'openpilot/common/hardware/comma', 'openpilot/system/manager', 'panda/python']
TREE_FILES = ['SConstruct', 'launch_env.sh', 'launch_chffrplus.sh', 'uv.lock']
SRC_EXT = {'.cc', '.h', '.py', '.json'}

# every pass-1 line a v1.0 tree must produce, one per patch
EXPECTED_PATCHED = [
  'Patched panda library with STM32F4',
  'Patched panda version check to skip for F4',
  'Patched pandad.py for the F4 panda',
  'Patched pandad.py: no lost-heartbeat check',
  'Patched spi.py PermissionError',
  'Patched dfu.py spi_list()',
  'Installed camerad/sensors/ar0231.cc',
  'Installed camerad/sensors/ar0231_registers.h',
  'Patched camerad/SConscript for AR0231',
  'Patched camerad/sensors/sensor.h for AR0231',
  'Patched camerad/cameras/bps_blobs.h: AR0231 entries restored',
  'Patched camerad/cameras/spectra.cc for AR0231',
  'Patched camerad/cameras/camera_common.cc for AR0231',
  'Patched camerad/cameras/camera_qcom2.cc for AR0231',
  'Installed pandad/panda_usb.cc',
  'Patched pandad/panda_comms.h for USB',
  'Patched pandad/panda.h for USB',
  'Patched pandad/panda.cc for USB',
  'Patched pandad/pandad.cc for USB',
  'Patched pandad/SConscript for USB',
  'Patched SConstruct: libusb vendored package',
  'Installed pandad/health_f4.h',
  'Patched pandad/panda.h for the F4 health packet',
  'Patched pandad/panda.cc for the F4 health packet',
  'Patched loggerd v4l_encoder.cc',
  'Patched hardware.h: tici in device_map',
  'Patched loggerd.h: livestream size for tici',
  'Installed common/hardware/comma/modem.py',
  'Patched process_config.py: modem process',
  'Patched hardware.py: uninstall gives Weston back',
]


def _copy_tree(dst: Path):
  for f in TREE_FILES:
    shutil.copy2(CAT / f, dst / f)
  for d in TREE_DIRS:
    for p in (CAT / d).rglob('*'):
      if p.is_file() and p.suffix in SRC_EXT or p.name == 'SConscript':
        if any(part in ('tests', 'test', '__pycache__') for part in p.relative_to(CAT).parts):
          continue
        out = dst / p.relative_to(CAT)
        out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(p, out)


@pytest.fixture(scope='module')
def pristine(tmp_path_factory):
  root = tmp_path_factory.mktemp('v10_tree')
  _copy_tree(root)
  return root


class Env:
  def __init__(self, base: Path):
    self.base = base
    self.bin = base / 'fakebin'
    self.bin.mkdir()
    self.sudo_log = base / 'sudo.log'
    for name in ('sudo', 'systemctl', 'mount'):
      f = self.bin / name
      f.write_text(f'#!/bin/sh\necho "{name} $*" >> {self.sudo_log}\nexit 0\n')
      f.chmod(f.stat().st_mode | stat.S_IEXEC)
    self.home = base / 'home'
    self.home.mkdir()

  def run(self, tree: Path, force=True):
    env = {'PATH': f'{self.bin}:{os.environ["PATH"]}', 'HOME': str(self.home), 'LANG': 'C',
           'C3_COMPAT_TREE_ONLY': '1'}
    if force:
      env['C3_COMPAT_FORCE'] = '1'
    # `source` like launch_chffrplus.sh does (the tici guard relies on `return`)
    r = subprocess.run(['bash', '-c', f'source "{BOOT}" "{tree}"; echo "rc=$?"'], env=env, cwd=self.base,
                       capture_output=True, text=True, timeout=120)
    return r.stdout + r.stderr

  def sudo_calls(self):
    return self.sudo_log.read_text().splitlines() if self.sudo_log.exists() else []


@pytest.fixture
def env(tmp_path):
  return Env(tmp_path)


def digest(root: Path):
  h = {}
  for p in sorted(root.rglob('*')):
    if p.is_file():
      h[str(p.relative_to(root))] = hashlib.sha256(p.read_bytes()).hexdigest()
  return h


@pytest.fixture
def tree(tmp_path, pristine):
  t = tmp_path / 'tree'
  shutil.copytree(pristine, t)
  return t


def test_every_patch_applies_to_the_v1_0_tree(env, tree):
  out = env.run(tree)
  assert 'WARNING' not in out, out
  assert out.strip().endswith('rc=0')
  assert 'Boot patch pass complete' in out
  for line in EXPECTED_PATCHED:
    assert line in out, f'missing: {line}\n{out}'
  # one line of output per patch: nothing applied that is not expected
  applied = [ln for ln in out.splitlines() if ('Patched' in ln or 'Installed' in ln)]
  assert len(applied) == len(EXPECTED_PATCHED), applied
  assert env.sudo_calls() == [], 'tree-only mode must not touch the device'


def test_second_pass_changes_nothing(env, tree):
  env.run(tree)
  before = digest(tree)
  out = env.run(tree)
  assert 'Patched' not in out and 'Installed' not in out and 'WARNING' not in out, out
  assert digest(tree) == before
  assert env.sudo_calls() == []


def test_patched_python_compiles(env, tree, tmp_path):
  env.run(tree)
  for rel in ['openpilot/selfdrive/pandad/pandad.py', 'panda/python/__init__.py', 'panda/python/constants.py',
              'panda/python/spi.py', 'panda/python/dfu.py', 'openpilot/system/manager/process_config.py',
              'openpilot/common/hardware/comma/modem.py', 'openpilot/common/hardware/comma/hardware.py']:
    py_compile.compile(str(tree / rel), cfile=str(tmp_path / 'x.pyc'), doraise=True)


def test_dfu_patch_hits_spi_list_only(env, tree):
  env.run(tree)
  src = (tree / 'panda/python/dfu.py').read_text()
  assert src.count('c3_compat') == 1
  body = src.split('def spi_list()')[1].split('def st_serial_to_dfu_serial')[0]
  assert 'except Exception:  # c3_compat' in body
  assert src.count('except PandaSpiException:') == 1   # spi_connect keeps its own handler


def test_patched_panda_library_knows_the_f4(env, tree):
  env.run(tree)
  src = (tree / 'panda/python/__init__.py').read_text()
  assert "HW_TYPE_DOS = b'\\x06'" in src and 'F4_DEVICES = [HW_TYPE_DOS]' in src
  assert 'INTERNAL_DEVICES = (HW_TYPE_TRES, HW_TYPE_CUATRO, HW_TYPE_DOS)' in src
  assert 'McuType.F4' in src


def test_usb_unplug_check_is_back_in_pandad(env, tree):
  env.run(tree)
  cc = (tree / 'openpilot/selfdrive/pandad/pandad.cc').read_text()
  assert cc.count('check_connected(panda)') == 2 and 'static bool check_connected' in cc
  h = (tree / 'openpilot/selfdrive/pandad/panda.h').read_text()
  assert 'bool connected();' in h and 'PandaCommsHandle' in h
  usb = (tree / 'openpilot/selfdrive/pandad/panda_usb.cc').read_text()
  assert 'timeout = 5' in usb   # 1.0's default bulk_write timeout 0 would block forever


def test_modem_is_carried_and_started_on_comma_hardware(env, tree):
  env.run(tree)
  cfg = (tree / 'openpilot/system/manager/process_config.py').read_text()
  assert 'PythonProcess("modem", "openpilot.common.hardware.comma.modem", always_run, enabled=COMMA_HARDWARE)' in cfg
  assert (tree / 'openpilot/common/hardware/comma/modem.py').read_bytes() == (PLUGIN / 'src/modem/modem.py').read_bytes()


def test_libusb_joins_the_vendored_packages(env, tree):
  env.run(tree)
  line = [ln for ln in (tree / 'SConstruct').read_text().splitlines() if ln.startswith('pkg_names')][0]
  assert "'libusb'" in line and 'c3_compat' in line and "'zstd'" in line


def test_uninstall_hands_weston_back_before_the_reboot(env, tree):
  env.run(tree)
  src = (tree / 'openpilot/common/hardware/comma/hardware.py').read_text()
  fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == 'uninstall')
  calls = []

  class Os:
    def system(self, cmd):
      calls.append(cmd)
      return 1                                  # a failed restore never stops the uninstall

    def sync(self):
      calls.append('sync')

  class Trigger:
    def __init__(self, path):
      self.path = path

    def touch(self):
      calls.append(f'touch {self.path}')

  class Hw:
    def reboot(self):
      calls.append('reboot')

  ns = {'os': Os(), 'Path': Trigger}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), 'hardware.py', 'exec'), ns)
  ns['uninstall'](Hw())
  assert calls == ['touch /data/__system_reset__',
                   'timeout 60 bash /data/plugins-runtime/c3_compat/stock_weston.sh', 'sync', 'reboot']
  assert (PLUGIN / 'stock_weston.sh').is_file()


# --- a missing anchor warns, names the file, leaves it byte-identical and does not stop the others ---

ANCHORS = [
  # (file, text the patch anchors on, warning fragment)
  ('openpilot/selfdrive/pandad/panda_comms.h', 'class PandaSpiHandle {', 'pandad/panda_comms.h'),
  ('openpilot/selfdrive/pandad/panda.cc', 'return PandaSpiHandle::list();', 'pandad/panda.cc'),
  ('openpilot/selfdrive/pandad/pandad.cc', 'void can_send_thread(Panda *panda, bool fake_send) {', 'pandad/pandad.cc'),
  ('openpilot/selfdrive/pandad/SConscript', "panda = env.Library('panda', ['panda.cc', 'spi.cc'])", 'pandad/SConscript'),
  ('SConstruct', 'pkg_names = [', 'SConstruct'),
  ('openpilot/selfdrive/pandad/pandad.py', 'HARDWARE.reset_internal_panda()', 'pandad.py'),
  ('openpilot/system/camerad/cameras/spectra.cc', 'init_sensor_lambda(new OS04C10)', 'camerad/cameras/spectra.cc'),
  ('openpilot/system/camerad/sensors/sensor.h', 'class OX03C10 : public SensorInfo {', 'camerad/sensors/sensor.h'),
  ('openpilot/system/loggerd/encoder/v4l_encoder.cc', 'VIDIOC_QUERYCAP failed', 'v4l_encoder.cc'),
  ('openpilot/common/hardware/comma/hardware.h', '{"tizi",', 'hardware.h'),
  ('openpilot/system/manager/process_config.py', 'PythonProcess("hardwared"', 'process_config.py'),
  ('openpilot/common/hardware/comma/hardware.py', 'Path("/data/__system_reset__").touch()', 'hardware.py'),
  ('panda/python/dfu.py', '    except PandaSpiException:\n      pass\n    return []', 'dfu.py'),
]


@pytest.mark.parametrize('rel, anchor, warn', ANCHORS)
def test_missing_anchor_warns_and_leaves_the_file_alone(env, tree, rel, anchor, warn):
  f = tree / rel
  text = f.read_text()
  assert anchor in text, f'test anchor {anchor!r} not in the v1.0 tree'
  f.write_text(text.replace(anchor, anchor.replace(anchor[0], '~', 1), 1))   # break the anchor
  broken = f.read_bytes()
  out = env.run(tree)
  assert out.strip().endswith('rc=0') and 'Boot patch pass complete' in out
  warns = [ln for ln in out.splitlines() if 'WARNING' in ln]
  assert any(warn in ln for ln in warns), (warn, warns)
  if rel.endswith('pandad/panda.cc'):
    # a second, independent patch (F4 health packet) legitimately edits panda.cc; the failed USB one must not have
    assert 'PandaUsbHandle' not in f.read_text() and 'c3_compat: USB' not in f.read_text()
  else:
    assert f.read_bytes() == broken, f'{rel} was modified although an anchor was missing'


# --- guards ---------------------------------------------------------------------------------------

def test_not_a_comma_three_means_no_patches(env, tree):
  before = digest(tree)
  out = env.run(tree, force=False)   # a PC has no 'comma tici' devicetree
  assert 'Not a comma three' in out and 'Patched' not in out and out.strip().endswith('rc=0')
  assert digest(tree) == before
  assert env.sudo_calls() == []


def test_script_has_no_agnos_flash_path():
  text = BOOT.read_text() + (PLUGIN / 'venv_sync.py').read_text()
  for forbidden in ('agnos.py', 'abctl', '/updater', 'flash_agnos', 'AGNOS_VERSION='):
    assert forbidden not in text, forbidden


def test_obsolete_pieces_are_gone():
  text = BOOT.read_text()
  assert not (PLUGIN / 'raylib_drm').exists()
  for gone in ('raylib_drm', '_raylib_cffi_comma', 'msgfmt', 'WAYLAND_DISPLAY', 'multilang', 'export NO_MASTER'):
    assert gone not in text, gone
  assert (PLUGIN / 'src' / 'modem' / 'modem.py').is_file()


def test_device_only_steps_are_all_behind_the_tree_only_switch():
  """Everything that uses sudo/systemctl/mount (plus the venv sync and the kgsl chmod) sits inside a
  `_c3_system` block or the (never tree-only) 2/2c section: the fake-sudo log is the runtime proof."""
  text = BOOT.read_text()
  assert text.count('if _c3_system; then') >= 3
  assert 'sudo chgrp gpu "$_dev"' in text and 'kgsl-3d0' in text   # upstream 1.0 no longer sets GPU perms


# --- the patched C++ still parses ------------------------------------------------------------------

CXX = shutil.which('clang++') or shutil.which('g++')
CAPNP_INC = CAT / '.venv/lib/python3.12/site-packages/capnproto/install/include'
GEN_INC = CAT / 'openpilot/cereal/gen/cpp'
LIBUSB_INC = CAT / '.venv/lib/python3.12/site-packages/comma_deps_libusb'


@pytest.mark.skipif(CXX is None or not CAPNP_INC.is_dir() or not GEN_INC.is_dir(),
                    reason='no C++ compiler or generated cereal headers in the catpilot checkout')
@pytest.mark.parametrize('rel', [
  'openpilot/selfdrive/pandad/panda.cc', 'openpilot/selfdrive/pandad/pandad.cc',
  'openpilot/selfdrive/pandad/panda_usb.cc', 'openpilot/selfdrive/pandad/spi.cc',
  'openpilot/system/camerad/sensors/ar0231.cc', 'openpilot/system/camerad/cameras/spectra.cc',
  'openpilot/system/camerad/cameras/camera_common.cc', 'openpilot/system/camerad/cameras/camera_qcom2.cc',
  'openpilot/system/loggerd/encoder/v4l_encoder.cc',
])
def test_patched_cxx_passes_a_syntax_check(env, tree, rel):
  env.run(tree)
  incs = [f'-I{tree}', f'-I{tree}/openpilot', f'-I{CAT}', f'-I{CAT}/openpilot', f'-I{GEN_INC}', f'-I{CAPNP_INC}',
          f'-I{CAT}/msgq_repo', f'-I{CAT}/opendbc_repo', f'-I{CAT}/panda', f'-I{PLUGIN}/src/linux_include']
  incs += [f'-I{p}' for p in LIBUSB_INC.rglob('include') if p.is_dir()]
  incs += [f'-I{p}' for p in (CAT / '.venv/lib/python3.12/site-packages').glob('comma_deps_*/install/include')]
  r = subprocess.run([CXX, '-std=c++20', '-fsyntax-only', '-w', *incs, str(tree / rel)],
                     capture_output=True, text=True, timeout=300)
  assert r.returncode == 0, r.stderr[-3000:]
