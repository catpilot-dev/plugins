"""raylib_patch: swap the venv's stock raylib comma backend for the CPU-rotating one.

A scratch "venv" and scratch assets in tmp dirs; `sudo` is faked: mounts are only recorded, every other
command runs for real on the scratch files. Nothing here touches the computer's venv or mounts.
"""
import hashlib
import logging
import lzma
import os
import stat
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

PLUGIN = Path(__file__).resolve().parents[1]
PLUGINS_DIR = PLUGIN.parent
if str(PLUGINS_DIR) not in sys.path:
  sys.path.insert(0, str(PLUGINS_DIR))

import c3_compat.raylib_patch as rp  # noqa: E402

ASSETS = PLUGIN / 'raylib_cpu_rotate'
SO = '_raylib_comma.abi3.so'
ORIGINAL = b'stock raylib from the wheel' * 1000
PATCHED = b'patched raylib, rotates on the CPU' * 1000
RW = ['sudo', 'mount', '-o', 'remount,rw', '/']
RO = ['sudo', 'mount', '-o', 'remount,ro', '/']


def sha(data: bytes) -> str:
  return hashlib.sha256(data).hexdigest()


class Sudo:
  """Stands in for subprocess.run: `sudo mount` is recorded only, `sudo <cmd>` runs <cmd> on the scratch files.
  `on[<cmd name>]` replaces one command (to fail it half way)."""
  def __init__(self):
    self.calls = []
    self.on = {}
    self._run = subprocess.run

  def __call__(self, cmd, **kw):
    self.calls.append(cmd)
    assert cmd[0] == 'sudo', cmd
    if cmd[1] in self.on:
      return self.on[cmd[1]](cmd)
    if cmd[1] == 'mount':
      return subprocess.CompletedProcess(cmd, 0, '', '')
    return self._run(cmd[1:], **kw)

  def mounts(self):
    return [c for c in self.calls if c[1] == 'mount']


class Venv:
  def __init__(self, base: Path):
    self.assets = base / 'assets'
    self.assets.mkdir()
    (self.assets / f'{SO}.xz').write_bytes(lzma.compress(PATCHED))
    (self.assets / f'{SO}.sha256').write_text(f'{sha(PATCHED)}  {SO}\n')
    (self.assets / f'{SO}.orig.sha256').write_text(f'{sha(ORIGINAL)}  {SO}\n')
    self.dir = base / 'site-packages' / 'raylib_nb'
    self.dir.mkdir(parents=True)
    self.target = self.dir / SO

  def install(self, data: bytes, mode=0o755):
    self.target.write_bytes(data)
    self.target.chmod(mode)

  def patch(self):
    return rp.patch_raylib(self.target, self.assets)


@pytest.fixture
def venv(tmp_path):
  return Venv(tmp_path)


@pytest.fixture
def sudo(monkeypatch):
  s = Sudo()
  monkeypatch.setattr(rp.subprocess, 'run', s)
  return s


def warnings(caplog):
  return [r for r in caplog.records if r.levelno >= logging.WARNING]


# --- the four states of the venv's file ---

def test_stock_library_is_replaced(venv, sudo, caplog):
  venv.install(ORIGINAL, mode=0o755)
  assert venv.patch() == 'replaced'
  assert venv.target.read_bytes() == PATCHED
  assert stat.S_IMODE(venv.target.stat().st_mode) == 0o755
  assert os.listdir(venv.dir) == [SO], 'no temp file left behind'
  assert sudo.calls[0] == RW and sudo.calls[-1] == RO
  assert sudo.mounts() == [RW, RO]
  assert warnings(caplog) == []
  # written next to the target and renamed over it: never a partial file under the real name
  moves = [c for c in sudo.calls if c[1] == 'mv']
  assert len(moves) == 1 and Path(moves[0][-2]).parent == venv.dir and moves[0][-1] == str(venv.target)


def test_already_patched_is_a_no_op_without_a_remount(venv, sudo, caplog):
  venv.install(PATCHED)
  assert venv.patch() == 'current'
  assert sudo.calls == [] and warnings(caplog) == []
  assert venv.target.read_bytes() == PATCHED


def test_unknown_library_gets_one_warning_and_is_left_alone(venv, sudo, caplog):
  venv.install(b'another raylib release')
  assert venv.patch() == 'unknown'
  assert sudo.calls == []
  assert venv.target.read_bytes() == b'another raylib release'
  assert len(warnings(caplog)) == 1 and sha(b'another raylib release') in warnings(caplog)[0].getMessage()


def test_missing_library_is_not_created(venv, sudo, caplog):
  assert venv.patch() == 'missing'
  assert sudo.calls == [] and not venv.target.exists()
  assert len(warnings(caplog)) == 1


def test_a_reinstall_of_raylib_is_patched_again(venv, sudo):
  venv.install(ORIGINAL)
  assert venv.patch() == 'replaced'
  venv.install(ORIGINAL)                       # venv_sync reinstalled the wheel
  assert venv.patch() == 'replaced'
  assert venv.target.read_bytes() == PATCHED


# --- failures: the old file survives and the rootfs is sealed again ---

def test_interrupted_write_keeps_the_original(venv, sudo, caplog):
  venv.install(ORIGINAL)
  def half(cmd):                               # `sudo install` dies after half of the file (disk full)
    Path(cmd[-1]).write_bytes(PATCHED[:100])
    return subprocess.CompletedProcess(cmd, 1, '', 'No space left on device')
  sudo.on['install'] = half
  assert venv.patch() == 'failed'
  assert venv.target.read_bytes() == ORIGINAL
  assert os.listdir(venv.dir) == [SO]
  assert sudo.calls[-1] == RO and len(warnings(caplog)) == 1


@pytest.mark.parametrize('exc', [subprocess.TimeoutExpired('install', 1), OSError('boom')])
def test_exception_in_the_middle_of_the_write_reseals(venv, sudo, exc):
  venv.install(ORIGINAL)
  def die(cmd):
    Path(cmd[-1]).write_bytes(PATCHED[:100])
    raise exc
  sudo.on['install'] = die
  assert venv.patch() == 'failed'
  assert venv.target.read_bytes() == ORIGINAL and os.listdir(venv.dir) == [SO]
  assert sudo.calls[-1] == RO


def test_ctrl_c_in_the_middle_of_the_write_still_reseals(venv, sudo):
  venv.install(ORIGINAL)
  def interrupt(cmd):
    raise KeyboardInterrupt
  sudo.on['install'] = interrupt
  with pytest.raises(KeyboardInterrupt):
    venv.patch()
  assert venv.target.read_bytes() == ORIGINAL and sudo.calls[-1] == RO


def test_a_copy_that_reads_back_wrong_is_not_renamed(venv, sudo):
  venv.install(ORIGINAL)
  def corrupt(cmd):
    Path(cmd[-1]).write_bytes(b'bit rot')
    return subprocess.CompletedProcess(cmd, 0, '', '')
  sudo.on['install'] = corrupt
  assert venv.patch() == 'failed'
  assert venv.target.read_bytes() == ORIGINAL and os.listdir(venv.dir) == [SO]
  assert not [c for c in sudo.calls if c[1] == 'mv']
  assert sudo.calls[-1] == RO


@pytest.mark.parametrize('step', ['sync', 'mv'])
def test_failed_sync_or_rename_keeps_the_original_and_reseals(venv, sudo, step):
  venv.install(ORIGINAL)
  sudo.on[step] = lambda cmd: subprocess.CompletedProcess(cmd, 1, '', 'nope')
  assert venv.patch() == 'failed'
  assert venv.target.read_bytes() == ORIGINAL and os.listdir(venv.dir) == [SO]
  assert sudo.calls[-1] == RO


def test_leftover_from_a_power_cut_does_not_get_in_the_way(venv, sudo):
  venv.install(ORIGINAL)
  (venv.dir / f'{SO}.c3_new').write_bytes(PATCHED[:10])
  assert venv.patch() == 'replaced'
  assert os.listdir(venv.dir) == [SO]


@pytest.mark.parametrize('broken', [b'not xz at all', lzma.compress(b'wrong content')])
def test_damaged_asset_never_opens_the_rootfs(venv, sudo, caplog, broken):
  venv.install(ORIGINAL)
  (venv.assets / f'{SO}.xz').write_bytes(broken)
  assert venv.patch() == 'failed'
  assert sudo.calls == [] and venv.target.read_bytes() == ORIGINAL
  assert len(warnings(caplog)) == 1


def test_missing_assets_do_not_raise(venv, sudo, tmp_path):
  venv.install(ORIGINAL)
  assert rp.patch_raylib(venv.target, tmp_path / 'nothing') == 'failed'
  assert sudo.calls == []


# --- run as boot_patch.sh runs it: a bare script, exit 0 whatever happens ---

def test_script_patches_with_a_fake_sudo_and_always_exits_zero(venv, tmp_path):
  fake = tmp_path / 'bin'
  fake.mkdir()
  log = tmp_path / 'sudo.log'
  (fake / 'sudo').write_text(f'#!/bin/sh\necho "$*" >> {log}\n[ "$1" = mount ] && exit 0\nexec "$@"\n')
  (fake / 'sudo').chmod(0o755)
  env = {'PATH': f'{fake}:{os.environ["PATH"]}'}
  script = [sys.executable, str(PLUGIN / 'raylib_patch.py'), '--target', str(venv.target), '--assets', str(venv.assets)]
  venv.install(ORIGINAL)
  r = subprocess.run(script, env=env, cwd=tmp_path, capture_output=True, text=True, timeout=60)
  assert r.returncode == 0, r.stderr
  assert venv.target.read_bytes() == PATCHED
  assert log.read_text().splitlines()[-1] == 'mount -o remount,ro /'
  venv.install(b'unknown')
  r = subprocess.run(script, env=env, cwd=tmp_path, capture_output=True, text=True, timeout=60)
  assert r.returncode == 0 and 'WARNING' in r.stderr


# --- the files this plugin ships ---

def pinned(name):
  return (ASSETS / name).read_text().split()[0]


def test_shipped_library_matches_its_sha256():
  assert pinned(f'{SO}.sha256').startswith('9640f4ec')
  assert sha(lzma.decompress((ASSETS / f'{SO}.xz').read_bytes())) == pinned(f'{SO}.sha256')
  assert pinned(f'{SO}.orig.sha256') != pinned(f'{SO}.sha256')
  assert 'restore_brightness' in (ASSETS / 'comma-cpu-rotate.patch').read_text() and (ASSETS / 'build_c3.sh').is_file()


def test_the_target_is_the_venvs_raylib_nb():
  assert str(rp.TARGET) == f'/usr/local/venv/lib/python3.12/site-packages/raylib_nb/{SO}'
  assert rp.ASSETS == ASSETS


def test_shipped_library_is_a_plain_git_file_not_lfs():
  """*.so goes to Git LFS in this repo, and a release's git bundle cannot carry LFS objects."""
  rel = [str(p.relative_to(PLUGIN)) for p in ASSETS.iterdir()]
  r = subprocess.run(['git', 'check-attr', 'filter', '--', *rel], cwd=PLUGIN, capture_output=True, text=True, timeout=60)
  if r.returncode != 0:
    pytest.skip('not a git checkout')
  assert rel and all(line.endswith(': unspecified') for line in r.stdout.splitlines()), r.stdout


CAT_LOCK = PLUGIN.parents[2] / 'catpilot' / 'uv.lock'


@pytest.mark.skipif(not CAT_LOCK.is_file(), reason='sibling catpilot checkout not found')
def test_original_sha_is_from_the_wheel_catpilot_pins():
  """The stock sha was read out of one wheel; a new raylib pin needs a rebuilt library (build_c3.sh)."""
  pkg = next(p for p in tomllib.loads(CAT_LOCK.read_text())['package'] if p['name'] == 'comma-deps-raylib')
  wheel = next(w for w in pkg['wheels'] if w['url'].endswith('manylinux_2_28_aarch64.whl'))
  assert wheel['hash'] == 'sha256:' + pinned('wheel.sha256')
  assert wheel['url'].endswith((ASSETS / 'wheel.sha256').read_text().split()[1])
