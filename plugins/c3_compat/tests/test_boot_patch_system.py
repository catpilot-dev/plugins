"""boot_patch.sh's venv steps and its environment, without a catpilot tree and without a device.

The script is either run in tree-only mode on an empty directory (environment), or one of its numbered
sections is cut out and run with fake `python3` / `sudo` (the real file's text, so the wiring is tested).
"""
import os
import subprocess
from pathlib import Path

import pytest

PLUGIN = Path(__file__).resolve().parents[1]
BOOT = PLUGIN / 'boot_patch.sh'


def _script(path: Path, body: str):
  path.write_text(f'#!/bin/sh\n{body}\n')
  path.chmod(0o755)
  return path


# --- RAYLIB_COMMA_CPU_ROTATE ---

def _launch(tmp_path, force, preset=None):
  """`source` it like launch_chffrplus.sh and report what a child process (the manager) sees."""
  env = {'PATH': os.environ['PATH'], 'HOME': str(tmp_path), 'C3_COMPAT_TREE_ONLY': '1'}
  if force:
    env['C3_COMPAT_FORCE'] = '1'
  if preset:
    env['RAYLIB_COMMA_CPU_ROTATE'] = preset
  tree = tmp_path / 'tree'
  tree.mkdir(exist_ok=True)
  r = subprocess.run(['bash', '-c', f'source "{BOOT}" "{tree}" >/dev/null; printenv RAYLIB_COMMA_CPU_ROTATE || echo unset'],
                     env=env, cwd=tmp_path, capture_output=True, text=True, timeout=60)
  return r.stdout.strip()


def test_cpu_rotation_is_exported_to_the_manager_on_the_comma_three(tmp_path):
  assert _launch(tmp_path, force=True) == '1'


def test_cpu_rotation_respects_a_preset_value(tmp_path):
  assert _launch(tmp_path, force=True, preset='2') == '2'


def test_cpu_rotation_is_not_set_on_other_devices(tmp_path):
  assert _launch(tmp_path, force=False) == 'unset'


# --- venv steps ---

class Section:
  def __init__(self, base: Path):
    self.base = base
    self.bin = base / 'bin'
    self.bin.mkdir()
    self.log = base / 'calls.log'
    self.op = base / 'openpilot'
    self.op.mkdir()
    (self.op / 'uv.lock').write_text('version = 1\n')
    self.runtime = base / 'c3_compat'
    self.runtime.mkdir()
    for name in ('venv_sync.py', 'raylib_patch.py'):
      (self.runtime / name).write_text('')
    self.payload_wheel = ''
    _script(self.bin / 'sudo', f'echo "sudo $*" >> {self.log}')
    # the PATH python3 answers only boot_patch's `import capnp` version probe: 0 = wrong version, install
    _script(self.bin / 'python3', 'exit ${CAPNP_PROBE_RC:-0}')

  def run(self, first: str, after: str, **env):
    text = BOOT.read_text()
    block = text[text.index(f'\n# {first}'):text.index(f'\n# {after}')]
    venv_py = _script(self.base / 'venv_python', f'echo "py $* OPENPILOT_DIR=$OPENPILOT_DIR" >> {self.log}\n'
                      f'case "$*" in *--payload-wheel*) [ -n "{self.payload_wheel}" ] && echo "{self.payload_wheel}";; '
                      '*) echo ran;; esac\nexit 0')
    pre = (f'OPENPILOT_DIR="{self.op}"; C3_COMPAT_DIR="{self.runtime}"; C3_PY="{venv_py}"; '
           f'VENV_SYNC="{self.runtime}/venv_sync.py"\n')
    r = subprocess.run(['bash', '-c', pre + block], env={'PATH': f'{self.bin}:{os.environ["PATH"]}', **env},
                       cwd=self.base, capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    return r.stdout

  def calls(self):
    return self.log.read_text().splitlines() if self.log.exists() else []


@pytest.fixture
def section(tmp_path):
  return Section(tmp_path)


def test_screen_library_is_installed_after_every_venv_sync(section):
  out = section.run('2. ', '2c.')
  pys = [c for c in section.calls() if c.startswith('py ')]
  assert len(pys) == 2, pys
  assert pys[0].startswith(f'py {section.runtime}/venv_sync.py --runtime-only') and f'OPENPILOT_DIR={section.op}' in pys[0]
  assert pys[1].startswith(f'py {section.runtime}/raylib_patch.py')
  assert out.count('[c3_compat] ran') == 2


def test_pycapnp_comes_from_the_index_without_a_payload_wheel(section):
  section.run('1b.', '1c.')
  calls = section.calls()
  assert f'--payload-wheel pycapnp==2.1.0 --lock {section.op}/uv.lock' in calls[0]
  assert calls[1:] == ['sudo mount -o remount,rw /',
                       'sudo /usr/local/venv/bin/pip install --quiet pycapnp==2.1.0',
                       'sudo mount -o remount,ro /']


def test_pycapnp_comes_from_the_payload_without_the_network(section):
  section.payload_wheel = '/data/openpilot/payload/wheels/pycapnp-2.1.0.whl'
  section.run('1b.', '1c.')
  assert f'sudo /usr/local/venv/bin/pip install --quiet --no-deps --no-index {section.payload_wheel}' in section.calls()
  assert section.calls()[-1] == 'sudo mount -o remount,ro /'


def test_pycapnp_already_pinned_touches_nothing(section):
  section.run('1b.', '1c.', CAPNP_PROBE_RC='1')
  assert section.calls() == []
