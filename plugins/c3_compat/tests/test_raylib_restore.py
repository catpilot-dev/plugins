"""raylib_patch --restore-stock: at uninstall, put back the raylib/pyray files AGNOS's screens import.

comma-deps-raylib writes over the .py files when venv_sync installs it, and catpilot 0.11.1 and older wrote
their own build over the compiled library too. A scratch site-packages and scratch assets
in tmp dirs; `sudo` is faked (mounts only recorded). Nothing here touches the computer's venv or mounts.
"""
import hashlib
import logging
import lzma
import os
import stat
import subprocess
import sys
from pathlib import Path

import pytest

PLUGIN = Path(__file__).resolve().parents[1]
PLUGINS_DIR = PLUGIN.parent
if str(PLUGINS_DIR) not in sys.path:
  sys.path.insert(0, str(PLUGINS_DIR))

import c3_compat.raylib_patch as rp  # noqa: E402
from c3_compat.tests.test_raylib_patch import RO, RW, Sudo  # noqa: E402

ASSETS = PLUGIN / 'raylib_stock'
SO = 'raylib/_raylib_cffi.cpython-312-aarch64-linux-gnu.so'
PY = ['pyray/__init__.py', 'raylib/__init__.py', 'raylib/colors.py', 'raylib/defines.py',
      'raylib/enums.py', 'raylib/version.py']
FILES = sorted([*PY, SO])


def sha(data: bytes) -> str:
  return hashlib.sha256(data).hexdigest()


def stock(rel):
  return f'# stock {rel}\n'.encode() * 50


def wheel(rel):
  return f'# comma-deps-raylib {rel}\n'.encode() * 70


class Site:
  """site-packages after venv_sync on a stock image: the new wheel's .py files over the stock ones, the
  compiled library still the image's."""
  def __init__(self, base: Path):
    self.assets = base / 'assets'
    self.site = base / 'site-packages'
    for rel in FILES:
      asset = self.assets / f'{rel}.xz'
      asset.parent.mkdir(parents=True, exist_ok=True)
      asset.write_bytes(lzma.compress(stock(rel)))
      target = self.site / rel
      target.parent.mkdir(parents=True, exist_ok=True)
      target.write_bytes(stock(rel) if rel == SO else wheel(rel))
      target.chmod(0o755 if rel == SO else 0o644)
    (self.assets / 'SHA256SUMS').write_text(''.join(f'{sha(stock(r))}  {r}\n' for r in FILES))

  def restore(self):
    return rp.restore_stock(self.site, self.assets)

  def contents(self):
    return {r: (self.site / r).read_bytes() for r in FILES if (self.site / r).is_file()}

  def leftovers(self):
    return [p for p in self.site.rglob('*.c3_new')]


@pytest.fixture
def site(tmp_path):
  return Site(tmp_path)


@pytest.fixture
def sudo(monkeypatch):
  s = Sudo()
  monkeypatch.setattr(rp.subprocess, 'run', s)
  return s


def moved(site, sudo):
  return [str(Path(c[-1]).relative_to(site.site)) for c in sudo.calls if c[1] == 'mv']


def mode(path):
  return stat.S_IMODE(path.stat().st_mode)


def warnings(caplog):
  return [r.getMessage() for r in caplog.records if r.levelno >= logging.WARNING]


def test_the_stock_files_come_back_in_one_writable_window(site, sudo, caplog):
  assert site.restore() == 'restored'
  assert site.contents() == {r: stock(r) for r in FILES}
  assert all(mode(site.site / r) == 0o644 for r in PY)
  assert sudo.mounts() == [RW, RO]
  assert sudo.calls[0] == RW and sudo.calls[-1] == RO
  assert moved(site, sudo) == PY, 'each .py renamed into place; the stock library is not touched'
  assert site.leftovers() == []
  assert warnings(caplog) == []


def test_stock_files_already_there_means_no_remount(site, sudo):
  for rel in PY:
    (site.site / rel).write_bytes(stock(rel))
  assert site.restore() == 'current'
  assert sudo.calls == []


def test_only_the_files_that_differ_are_written(site, sudo):
  for rel in PY[:4]:
    (site.site / rel).write_bytes(stock(rel))
  assert site.restore() == 'restored'
  assert moved(site, sudo) == PY[4:]


@pytest.mark.parametrize('library', [b'the DRM build catpilot 0.11.1 copied here', b'something nobody knows', None],
                         ids=['0.11.1', 'unknown', 'missing'])
def test_any_other_library_is_replaced_by_the_stock_one(site, sudo, caplog, library):
  if library is None:
    (site.site / SO).unlink()
  else:
    (site.site / SO).write_bytes(library)
  assert site.restore() == 'restored'
  assert site.contents() == {r: stock(r) for r in FILES}
  assert mode(site.site / SO) == 0o755
  assert sorted(moved(site, sudo)) == FILES
  assert sudo.mounts() == [RW, RO]
  assert site.leftovers() == []
  assert warnings(caplog) == []


def test_a_replaced_library_alone_is_restored(site, sudo):
  for rel in PY:
    (site.site / rel).write_bytes(stock(rel))
  (site.site / SO).write_bytes(b'DRM build')
  assert site.restore() == 'restored'
  assert moved(site, sudo) == [SO]


@pytest.mark.parametrize('rel', [SO, PY[-1]], ids=['library', 'python'])
@pytest.mark.parametrize('damage', ['corrupt', 'wrong', 'missing'])
def test_a_bad_asset_writes_nothing_at_all(site, sudo, caplog, damage, rel):
  (site.site / SO).write_bytes(b'DRM build')
  before = site.contents()
  asset = site.assets / f'{rel}.xz'
  if damage == 'corrupt':
    asset.write_bytes(b'not xz')
  elif damage == 'wrong':
    asset.write_bytes(lzma.compress(b'something else'))
  else:
    asset.unlink()
  assert site.restore() == 'failed'
  assert sudo.calls == []
  assert site.contents() == before
  assert len(warnings(caplog)) == 1


def test_no_site_packages_nothing_is_created(site, sudo, caplog):
  site.site = site.site.parent / 'nowhere'
  assert site.restore() == 'failed'
  assert sudo.calls == [] and not site.site.exists()
  assert len(warnings(caplog)) == 1


@pytest.mark.parametrize('command', ['install', 'sync', 'mv'])
def test_a_failing_write_reseals_leaves_no_temp_and_does_not_raise(site, sudo, caplog, command):
  sudo.on[command] = lambda cmd: subprocess.CompletedProcess(cmd, 1, '', 'No space left on device')
  before = site.contents()
  assert site.restore() == 'failed'
  assert sudo.mounts() == [RW, RO] and sudo.calls[-1] == RO
  assert site.leftovers() == []
  assert site.contents() == before
  assert 'No space left' in warnings(caplog)[0]


def test_a_hanging_command_is_a_failure_not_a_traceback(site, sudo):
  def hang(cmd):
    raise subprocess.TimeoutExpired(cmd, 60)
  sudo.on['sync'] = hang
  assert site.restore() == 'failed'
  assert sudo.mounts() == [RW, RO]


def test_stale_bytecode_of_the_replaced_files_goes(site, sudo):
  cache = site.site / 'raylib' / '__pycache__'
  cache.mkdir()
  for name in ('__init__.cpython-312.pyc', 'enums.cpython-312.pyc', '_backend.cpython-312.pyc'):
    (cache / name).write_bytes(b'pyc')
  assert site.restore() == 'restored'
  assert os.listdir(cache) == ['_backend.cpython-312.pyc']


def test_a_removed_package_directory_is_recreated(site, sudo):
  (site.site / 'pyray' / '__init__.py').unlink()
  (site.site / 'pyray').rmdir()
  assert site.restore() == 'restored'
  assert site.contents() == {r: stock(r) for r in FILES}


def test_command_line_restores_through_a_real_sudo_process_and_exits_zero(site, tmp_path):
  fake = tmp_path / 'bin'
  fake.mkdir()
  (fake / 'sudo').write_text('#!/bin/sh\n[ "$1" = mount ] && exit 0\nexec "$@"\n')
  (fake / 'sudo').chmod(0o755)
  argv = [sys.executable, str(PLUGIN / 'raylib_patch.py'), '--restore-stock', '--stock-assets', str(site.assets), '--site']
  env = {'PATH': f'{fake}:{os.environ["PATH"]}'}
  r = subprocess.run([*argv, str(site.site)], env=env, capture_output=True, text=True, timeout=60)
  assert r.returncode == 0, r.stderr
  assert site.contents() == {rel: stock(rel) for rel in FILES}
  r = subprocess.run([*argv, str(tmp_path / 'nowhere')], env=env, capture_output=True, text=True, timeout=60)
  assert r.returncode == 0, r.stderr
  assert not (tmp_path / 'nowhere').exists()


# --- what ships ---

def test_shipped_files_match_their_sha256():
  sums = dict(reversed(line.split()) for line in (ASSETS / 'SHA256SUMS').read_text().splitlines())
  assert sorted(sums) == FILES
  for rel, want in sums.items():
    assert sha(lzma.decompress((ASSETS / f'{rel}.xz').read_bytes())) == want, rel
  assert sorted(str(p.relative_to(ASSETS))[:-3] for p in ASSETS.rglob('*.xz')) == FILES


def test_shipped_library_is_the_images():
  sums = dict(reversed(line.split()) for line in (ASSETS / 'SHA256SUMS').read_text().splitlines())
  assert sums[SO] == '0d412b67841aac96f81c518e81bbae788f577164a523d0a99fc457c240b1a926'
  assert lzma.decompress((ASSETS / f'{SO}.xz').read_bytes())[:4] == b'\x7fELF'


def test_shipped_with_origin_and_licence():
  notice = (ASSETS / 'NOTICE').read_text()
  assert 'github.com/commaai/raylib-python-cffi' in notice
  assert 'EPL-2.0 OR GPL-2.0 WITH Classpath-exception-2.0' in notice
  assert '_raylib_cffi' in notice and 'zlib' in notice   # the compiled module carries raylib itself
  assert (ASSETS / 'LICENSE').read_text().startswith('Eclipse Public License - v 2.0')


def test_shipped_assets_are_not_lfs():
  files = [str(p) for p in ASSETS.rglob('*') if p.is_file()]
  r = subprocess.run(['git', 'check-attr', 'filter', *files], cwd=PLUGIN, capture_output=True, text=True, check=True)
  assert r.stdout.splitlines() and all(line.endswith(': unspecified') for line in r.stdout.splitlines())
