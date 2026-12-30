"""install.d/pyzmq_check.sh: pyzmq for the plugin bus on devices whose venv lacks it (openpilot 1.0 dropped it).

Runs the real function with a fake venv python, a fake sudo/mount and a scratch uv.lock: idempotent (no pip when
the version matches), offline-safe (never fails the install, leaves a marker), reads the pin from uv.lock, and
does nothing off-device or on a dry run.
"""
import hashlib
import os
import stat
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
SCRIPT = REPO / 'install.d' / 'pyzmq_check.sh'

LOCK = '''version = 1

[[package]]
name = "numpy"
version = "2.5.3"

[[package]]
name = "pyzmq"
version = "27.2.0"
'''


class Dev:
  """A scratch 'device': venv python, uv.lock, plugins dest, command log."""
  def __init__(self, base: Path):
    self.base = base
    self.bin = base / 'bin'
    self.bin.mkdir()
    self.log = base / 'calls.log'
    self.have = base / 'pyzmq_version'
    self.root = base / 'openpilot'
    self.root.mkdir()
    (self.root / 'uv.lock').write_text(LOCK)
    self.dest = base / 'plugins-runtime'
    self.dest.mkdir()
    self.py = base / 'venv_python'
    self.py.write_text(f'''#!/bin/sh
if [ "$1" = "-c" ]; then
  [ -f "{self.have}" ] && cat "{self.have}" || exit 1
  exit 0
fi
echo "pip $*" >> "{self.log}"
if [ -n "$PIP_FAIL" ]; then echo "WARNING: Failed to establish a new connection" >&2; exit 1; fi
for a in "$@"; do case "$a" in pyzmq==*) echo "${{a#pyzmq==}}" > "{self.have}";; *pyzmq-*.whl) echo 27.2.0 > "{self.have}";; esac; done
exit 0
''')
    self.py.chmod(self.py.stat().st_mode | stat.S_IEXEC)
    for name, body in (('sudo', 'exec "$@"'), ('mount', 'echo "mount $*" >> "%s"; if [ $# -eq 0 ]; then echo "/dev/x on / type ext4 (ro,relatime)"; fi' % self.log)):
      f = self.bin / name
      f.write_text(f'#!/bin/sh\n{body}\n')
      f.chmod(f.stat().st_mode | stat.S_IEXEC)

  def run(self, have=None, pip_fail=False, dry_run=False, device=True, lock=None):
    if have is not None:
      self.have.write_text(have + '\n')
    if lock is not None:
      (self.root / 'uv.lock').write_text(lock)
    env = {'PATH': f'{self.bin}:{os.environ["PATH"]}', 'PLUGINS_VENV_PY': str(self.py)}
    if device:
      env['PLUGINS_FORCE_PYZMQ_CHECK'] = '1'
    if pip_fail:
      env['PIP_FAIL'] = '1'
    script = (f'set -euo pipefail; log(){{ echo "[install] $*"; }}; warn(){{ echo "[install] WARNING: $*" >&2; }}; '
              f'DRY_RUN={"true" if dry_run else "false"}; OPENPILOT_ROOT="{self.root}"; PLUGINS_DEST="{self.dest}"; '
              f'source "{SCRIPT}"; ensure_pyzmq; echo "rc=$?"')
    r = subprocess.run(['bash', '-c', script], env=env, capture_output=True, text=True, timeout=60)
    return r.stdout + r.stderr

  def calls(self):
    return self.log.read_text().splitlines() if self.log.exists() else []

  def pips(self):
    return [c for c in self.calls() if c.startswith('pip ')]


@pytest.fixture
def dev(tmp_path):
  return Dev(tmp_path)


def test_missing_pyzmq_is_installed_at_the_lock_pin(dev):
  out = dev.run()
  assert 'rc=0' in out
  assert len(dev.pips()) == 1 and 'pyzmq==27.2.0' in dev.pips()[0]
  assert '--timeout 10' in dev.pips()[0] and '--retries 1' in dev.pips()[0]
  assert dev.have.read_text().strip() == '27.2.0'
  assert not (dev.dest / '.pyzmq_missing').exists()
  # the read-only rootfs is opened for the install and sealed again
  assert [c for c in dev.calls() if c.startswith('mount -o')] == ['mount -o remount,rw /', 'mount -o remount,ro /']


def test_matching_version_is_a_no_op(dev):
  out = dev.run(have='27.2.0')
  assert 'rc=0' in out and dev.pips() == []
  assert [c for c in dev.calls() if c.startswith('mount -o')] == []   # not even a remount


def test_second_run_is_a_no_op(dev):
  dev.run()
  assert len(dev.pips()) == 1
  dev.run()
  assert len(dev.pips()) == 1


def test_wrong_version_is_replaced_by_the_pinned_one(dev):
  dev.run(have='26.0.0')
  assert len(dev.pips()) == 1 and 'pyzmq==27.2.0' in dev.pips()[0]


def test_pin_follows_the_lock_not_a_constant(dev):
  dev.run(have='27.2.0', lock=LOCK.replace('27.2.0', '28.0.1'))
  assert 'pyzmq==28.0.1' in dev.pips()[0]


def test_offline_logs_loudly_leaves_a_marker_and_never_fails_the_install(dev):
  out = dev.run(pip_fail=True)
  assert 'rc=0' in out                       # set -e install.sh must go on
  assert 'WARNING' in out and 'pyzmq==27.2.0 NOT installed' in out and 'plugind' in out
  assert (dev.dest / '.pyzmq_missing').read_text().startswith('pyzmq==27.2.0 missing')
  assert [c for c in dev.calls() if c.startswith('mount -o')][-1] == 'mount -o remount,ro /'


def test_marker_is_cleared_once_pyzmq_is_there(dev):
  dev.run(pip_fail=True)
  assert (dev.dest / '.pyzmq_missing').exists()
  dev.run()
  assert not (dev.dest / '.pyzmq_missing').exists()


def test_not_a_device_does_nothing(dev):
  out = dev.run(device=False)           # no /AGNOS here
  assert 'rc=0' in out and dev.calls() == []


def test_dry_run_installs_nothing(dev):
  out = dev.run(dry_run=True)
  assert 'PIP pyzmq==27.2.0' in out and dev.pips() == []


@pytest.mark.parametrize('lock', ['', 'not toml ['])
def test_unreadable_or_pinless_lock_is_skipped_with_a_warning(dev, lock):
  out = dev.run(have='1.0', lock=lock)
  assert 'rc=0' in out and 'no pyzmq pin' in out and dev.pips() == []


WHEEL = 'pyzmq-27.2.0-cp312-abi3-manylinux_2_28_aarch64.whl'
RELEASE_LOCK = LOCK + f'''wheels = [{{ url = "https://files.example/{WHEEL}", hash = "sha256:{hashlib.sha256(b'wheel').hexdigest()}" }}]
'''


def _payload(dev, data):
  wheels = dev.root / 'payload' / 'wheels'
  wheels.mkdir(parents=True)
  (wheels / WHEEL).write_bytes(data)
  return wheels / WHEEL


def test_payload_wheel_is_installed_without_the_network(dev):
  whl = _payload(dev, b'wheel')
  out = dev.run(lock=RELEASE_LOCK)
  assert 'rc=0' in out and len(dev.pips()) == 1
  pip = dev.pips()[0]
  assert pip.endswith(f'--no-deps --no-index {whl}') and 'pyzmq==' not in pip
  assert dev.have.read_text().strip() == '27.2.0'


def test_payload_wheel_with_another_sha_falls_back_to_the_index(dev):
  _payload(dev, b'damaged')
  dev.run(lock=RELEASE_LOCK)
  assert len(dev.pips()) == 1 and dev.pips()[0].endswith(' pyzmq==27.2.0')


def test_install_sh_wires_the_check_in():
  text = (REPO / 'install.sh').read_text()
  assert 'source "$SCRIPT_DIR/install.d/pyzmq_check.sh"' in text
  assert text.index('\nensure_pyzmq\n') > text.index('install_plugins\n')
