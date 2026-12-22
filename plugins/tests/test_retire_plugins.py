"""install.d/retire_plugins.sh: removes the runtime dirs of retired plugins (pace_lift, lane_keeping).

install_plugins never deletes a runtime dir that vanished from the repo, so without this step a device
would keep loading the old copies. The step runs at every boot under `set -euo pipefail`: a failed
delete must not stop the rest of install.sh (the cereal step).

SAFETY: install.sh itself is never run or sourced (it auto-detects ~/openpilot and defaults to the real
/data/plugins-runtime); it is only read as text. Everything deleted lives under pytest's tmp_path, and rm
is stubbed out in the empty-or-root PLUGINS_DEST cases.
"""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
RETIRE = REPO / 'install.d' / 'retire_plugins.sh'
INSTALL = REPO / 'install.sh'
RETIRED = ('pace_lift', 'lane_keeping')

if shutil.which('bash') is None:
  pytest.skip('bash not available', allow_module_level=True)

_HELPERS = '''
log()  { echo "[install] $*"; }
warn() { echo "[install] WARNING: $*" >&2; }
'''


def _plugin(runtime: Path, name: str):
  d = runtime / name
  (d / 'data').mkdir(parents=True)
  (d / 'plugin.json').write_text('{"id": "%s"}' % name)
  (d / 'hook.py').write_text('')
  (d / 'data' / 'SomeParam').write_text('0')


@pytest.fixture
def runtime(tmp_path) -> Path:
  """A runtime dir as a device carries it: retired and live plugins plus files that are in no repo."""
  rt = tmp_path / 'runtime'
  assert str(rt.resolve()).startswith(str(tmp_path.resolve()) + os.sep)
  for name in (*RETIRED, 'speedlimitd', 'c3_compat', 'lane_keeping_custom'):
    _plugin(rt, name)
  (rt / 'lane_keeping' / '.enforced').touch()
  (rt / 'pace_lift' / '.disabled').touch()
  (rt / 'c3_compat' / '.enforced').touch()
  (rt / 'config.py').write_text('X = 1\n')
  (rt / '.pids').mkdir()
  (rt / '.pids' / 'speedlimitd.pid').write_text('123')
  (rt / 'stray.log').write_text('log\n')
  return rt


def _run(tmp_path: Path, dest, body='retire_plugins\necho AFTER', dry_run=False, helpers=True, prelude=''):
  script = f'set -euo pipefail\n{_HELPERS if helpers else ""}{prelude}\nsource "$RETIRE"\n{body}\n'
  env = {'PATH': os.environ.get('PATH', '/usr/bin:/bin'), 'HOME': str(tmp_path), 'LANG': 'C.UTF-8',
         'RETIRE': str(RETIRE), 'DRY_RUN': 'true' if dry_run else 'false'}
  if dest is not None:
    env['PLUGINS_DEST'] = str(dest)
  return subprocess.run(['bash', '-c', script], env=env, cwd=tmp_path, capture_output=True, text=True, timeout=30)


def _snapshot(root: Path) -> dict:
  return {str(p.relative_to(root)): (p.read_bytes() if p.is_file() else None) for p in sorted(root.rglob('*'))}


def _without_retired(snap: dict) -> dict:
  return {k: v for k, v in snap.items() if k.split(os.sep)[0] not in RETIRED}


@pytest.mark.parametrize('helpers', [True, False])
def test_removes_exactly_the_retired_dirs(tmp_path, runtime, helpers):
  """Both dirs go with their data/ and markers; every other plugin and non-repo file is untouched."""
  before = _snapshot(runtime)
  r = _run(tmp_path, runtime, helpers=helpers)
  assert r.returncode == 0 and 'AFTER' in r.stdout, r.stdout + r.stderr
  assert _snapshot(runtime) == _without_retired(before)
  for name in RETIRED:
    assert not (runtime / name).exists()
    assert str(runtime / name) in r.stdout
  assert r.stderr == ''


def test_second_run_is_a_silent_noop(tmp_path, runtime):
  _run(tmp_path, runtime)
  before = _snapshot(runtime)
  r = _run(tmp_path, runtime)
  assert r.returncode == 0
  assert _snapshot(runtime) == before
  assert r.stdout == 'AFTER\n' and r.stderr == ''


def test_dry_run_only_prints(tmp_path, runtime):
  before = _snapshot(runtime)
  r = _run(tmp_path, runtime, dry_run=True)
  assert r.returncode == 0
  assert _snapshot(runtime) == before
  for name in RETIRED:
    assert str(runtime / name) in r.stdout


@pytest.mark.parametrize('dest', [None, '', '/', '//'])
def test_refuses_an_empty_or_root_dest(tmp_path, dest):
  """rm is replaced by a recorder, so a broken guard fails the test instead of deleting /<plugin>."""
  r = _run(tmp_path, dest, body='rc=0; retire_plugins || rc=$?; echo "RC=$rc"',
           prelude='rm() { echo "RM-CALLED $*"; }')
  assert r.returncode == 0, r.stderr
  assert 'RM-CALLED' not in r.stdout
  assert 'RC=0' not in r.stdout and 'RC=' in r.stdout
  assert 'WARNING' in r.stderr


def test_failed_delete_warns_and_carries_on(tmp_path, runtime):
  """Under errexit the caller still reaches its next step, and the other dir is still removed."""
  r = _run(tmp_path, runtime, prelude='rm() { if [[ "$*" == *pace_lift* ]]; then return 1; fi; command rm "$@"; }')
  assert r.returncode == 0 and 'AFTER' in r.stdout, r.stdout + r.stderr
  assert 'WARNING' in r.stderr and 'pace_lift' in r.stderr
  assert (runtime / 'pace_lift').is_dir()
  assert not (runtime / 'lane_keeping').exists()


def test_install_sh_retires_after_the_copy_and_before_the_cereal_step():
  lines = INSTALL.read_text().splitlines()
  assert 'source "$SCRIPT_DIR/install.d/retire_plugins.sh"' in lines
  call = next(i for i, ln in enumerate(lines) if ln.startswith('retire_plugins'))
  assert lines.index('install_plugins') < call < lines.index('mapd_migrate overlay_cereal')


def test_retired_plugins_are_not_in_the_repo():
  """Otherwise install_plugins would copy them back on every run."""
  for name in RETIRED:
    assert not (REPO / 'plugins' / name / 'plugin.json').exists()
