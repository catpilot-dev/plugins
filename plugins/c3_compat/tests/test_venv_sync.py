"""venv_sync: lock parsing for the C3, the uv.lock fast path and hash-pinned installs."""
import importlib
import os
import subprocess
import sys

import pytest

_PLUGINS_DIR = __import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))))
if _PLUGINS_DIR not in sys.path:
  sys.path.insert(0, _PLUGINS_DIR)


@pytest.fixture
def vs(monkeypatch, tmp_path):
  monkeypatch.setenv("OPENPILOT_DIR", str(tmp_path))
  monkeypatch.setenv("PLUGINS_RUNTIME_DIR", str(tmp_path / "rt"))
  import config
  importlib.reload(config)
  import plugins.c3_compat.venv_sync as mod
  importlib.reload(mod)
  yield mod
  # the shared `config` module was reloaded under the patched env: put it back
  # for the other plugins' suites once monkeypatch has restored the env
  monkeypatch.undo()
  importlib.reload(config)


# openpilot 0.11.2's comma-deps-* wheels are tagged py3-none-manylinux_2_28_aarch64:
# no cp312 / abi3 in the name, but built for the C3 (glibc 2.39 >= 2.28).
@pytest.mark.parametrize("fn, ok", [
  ("comma_deps_raylib-6.0.0.1.post103-py3-none-manylinux_2_28_aarch64.whl", True),
  ("comma_deps_acados-0.2.2.post103-py3-none-manylinux_2_28_x86_64.whl", False),
  ("comma_deps_acados-0.2.2.post103-py3-none-macosx_11_0_arm64.whl", False),
  ("numpy-2.5.3-cp312-cp312-manylinux_2_28_aarch64.whl", True),
  ("some-1.0-py3-none-any.whl", True),
])
def test_wheel_matches_target_accepts_py3_none_manylinux_aarch64(vs, fn, ok):
  assert vs._wheel_matches_target("https://x/" + fn) is ok


def test_runs_as_a_script_without_pythonpath(tmp_path):
  """boot_patch.sh runs venv_sync.py as a bare script before launch_chffrplus.sh exports PYTHONPATH:
  the shared `config` module (runtime root, one directory up) must be importable from the script itself."""
  import os, subprocess
  script = os.path.join(_PLUGINS_DIR, 'c3_compat', 'venv_sync.py')
  env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
  r = subprocess.run([sys.executable, script, '--help'], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=60)
  assert r.returncode == 0, r.stderr
  assert 'usage' in r.stdout.lower()


LOCK_OPTIONAL_NATIVE = '''
[[package]]
name = "openpilot"
version = "0.1.0"
source = { editable = "." }
dependencies = [{ name = "numpy" }]

[package.optional-dependencies]
testing = [{ name = "comma-deps-libusb" }, { name = "pytest" }]

[[package]]
name = "numpy"
version = "2.5.3"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/numpy-2.5.3-cp312-cp312-manylinux_2_28_aarch64.whl", hash = "sha256:aa" }]

[[package]]
name = "comma-deps-libusb"
version = "1.0.29.post103"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/comma_deps_libusb-1.0.29.post103-py3-none-manylinux_2_28_aarch64.whl", hash = "sha256:bb" }]

[[package]]
name = "pytest"
version = "8.0.0"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/pytest-8.0.0-py3-none-any.whl", hash = "sha256:cc" }]
'''


def test_runtime_only_keeps_optional_comma_deps_wheels(vs):
  """SConstruct imports every vendored comma-deps-* package it links (c3_compat adds libusb for pandad USB);
  upstream lists some of them only under optional-dependencies, so --runtime-only must still install them."""
  pkgs = vs.parse_lock_packages(LOCK_OPTIONAL_NATIVE, runtime_only=True)
  assert 'numpy' in pkgs
  assert 'comma-deps-libusb' in pkgs
  assert 'pytest' not in pkgs


# --- uv.lock fast path: lock hash + venv fingerprint, kept in the preserved data/ dir ---

LOCK_TEXT = '''
[[package]]
name = "numpy"
version = "2.5.3"
source = { registry = "https://pypi.org/simple" }

[[package]]
name = "comma-deps-raylib"
version = "6.0.0.1.post103"
source = { registry = "https://pypi.org/simple" }
'''


@pytest.fixture
def synced(vs, tmp_path, monkeypatch):
  """A venv at tmp_path/site, a uv.lock, and a find_actions that reports the venv in sync."""
  site = tmp_path / "site"
  site.mkdir()
  vs.VENV_SITE = str(site)
  (tmp_path / "uv.lock").write_text(LOCK_TEXT)
  vs.LOCAL_LOCK = str(tmp_path / "uv.lock")
  calls = []
  def _find_actions(packages):
    calls.append(packages)
    return []
  monkeypatch.setattr(vs, "find_actions", _find_actions)
  return vs, site, calls


def test_hash_cache_lives_in_preserved_data_dir(vs, tmp_path):
  """install.sh rm -rf's the plugin runtime dir on every boot, keeping only data/ (+ markers)."""
  import config
  assert vs.HASH_CACHE == str(config.plugin_data_dir("c3_compat") / ".venv_synced_hash")
  assert vs.HASH_CACHE == str(tmp_path / "rt" / "c3_compat" / "data" / ".venv_synced_hash")


def test_sync_writes_hash_and_fingerprint(synced):
  vs, site, calls = synced
  r = vs.ensure_venv()
  assert r["synced"] is True and r["cached"] is False and len(calls) == 1
  with open(vs.HASH_CACHE) as f:
    fields = f.read().split()
  assert fields == [vs.sha256_of(LOCK_TEXT), str(os.stat(site).st_mtime_ns)]


def test_fast_path_when_hash_and_fingerprint_match(synced):
  vs, site, calls = synced
  vs.ensure_venv()
  r = vs.ensure_venv()
  assert r["cached"] is True
  assert len(calls) == 1   # second run did not re-check the venv


def test_no_fast_path_when_site_packages_changed(synced):
  vs, site, calls = synced
  vs.ensure_venv()
  st = os.stat(site)
  os.utime(site, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000_000))   # pip added/removed a package, or a reflash
  r = vs.ensure_venv()
  assert r["cached"] is False and len(calls) == 2


def test_no_fast_path_when_lock_changed(synced, tmp_path):
  vs, site, calls = synced
  vs.ensure_venv()
  (tmp_path / "uv.lock").write_text(LOCK_TEXT.replace("2.5.3", "2.5.4"))
  r = vs.ensure_venv()
  assert r["cached"] is False and len(calls) == 2


def test_old_one_field_cache_is_a_miss(synced):
  vs, site, calls = synced
  os.makedirs(os.path.dirname(vs.HASH_CACHE), exist_ok=True)
  with open(vs.HASH_CACHE, "w") as f:
    f.write(vs.sha256_of(LOCK_TEXT))   # pre-fingerprint format
  r = vs.ensure_venv()
  assert r["cached"] is False and len(calls) == 1


def test_no_fast_path_without_venv_site(synced, tmp_path):
  vs, site, calls = synced
  vs.ensure_venv()
  vs.VENV_SITE = str(tmp_path / "missing")
  r = vs.ensure_venv()
  assert r["cached"] is False and len(calls) == 2
  vs.ensure_venv()
  assert len(calls) == 3   # never cached while VENV_SITE can't be stat'ed


def test_fingerprint_read_after_installs(synced, monkeypatch):
  """The cached fingerprint is the venv state after pip ran, not before."""
  vs, site, calls = synced
  act = vs.PackageAction("numpy", "", "2.4.2", "https://x/numpy.whl", "", "install")
  monkeypatch.setattr(vs, "find_actions", lambda packages: [act])
  def _install(actions, dry_run=False, **kwargs):
    (site / "numpy-2.4.2.dist-info").mkdir()   # what pip does to site-packages
    st = os.stat(site)
    os.utime(site, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000_000))
    return {"installed": [{"name": "numpy"}], "failed": [], "skipped": []}
  monkeypatch.setattr(vs, "install_packages", _install)
  vs.ensure_venv()
  monkeypatch.setattr(vs, "find_actions", lambda packages: calls.append(packages) or [])
  r = vs.ensure_venv()
  assert r["cached"] is True and calls == []


# --- uv.lock wheel hashes are enforced by pip via a #sha256= URL fragment ---

def test_pip_spec_appends_lock_hash(vs):
  act = vs.PackageAction("numpy", "", "2.5.3", "https://files.example/numpy-2.5.3.whl", "ab12", "install")
  assert vs._pip_spec(act) == "https://files.example/numpy-2.5.3.whl#sha256=ab12"


def test_pip_spec_without_hash_is_plain_url(vs):
  act = vs.PackageAction("numpy", "", "2.5.3", "https://files.example/numpy-2.5.3.whl", "", "install")
  assert vs._pip_spec(act) == "https://files.example/numpy-2.5.3.whl"


def test_lock_hash_reaches_pip_command(vs, monkeypatch):
  pkgs = vs.parse_lock_packages(LOCK_OPTIONAL_NATIVE)
  assert pkgs["numpy"].wheel_hash == "aa"   # "sha256:" prefix stripped
  act = vs.PackageAction("numpy", "", "2.5.3", pkgs["numpy"].wheel_url, pkgs["numpy"].wheel_hash, "install")
  cmds = []
  def _run(cmd, **kwargs):
    cmds.append(cmd)
    return subprocess.CompletedProcess(cmd, 0, "", "")
  monkeypatch.setattr(vs.subprocess, "run", _run)
  r = vs.install_packages([act])
  assert r["failed"] == []
  pip = [c for c in cmds if vs.VENV_PIP in c]
  assert len(pip) == 1
  assert pip[0][-1] == "https://files.example/numpy-2.5.3-cp312-cp312-manylinux_2_28_aarch64.whl#sha256=aa"


# --- openpilot 1.0 ------------------------------------------------------------------------------
# v1.0's lock has msgq-ipc (a `build` extra: nanobind, scons) sorting before `openpilot`, and nanobind
# is only reachable through it. The pre-1.0 root detection (first package with optional-dependencies)
# picked msgq-ipc and the sync covered ONE package: no nanobind, no pyzmq, silently.

LOCK_V10 = '''
version = 1

[[package]]
name = "comma-deps-raylib"
version = "6.0.0.1.post115"
source = { registry = "https://pypi.org/simple" }
dependencies = [{ name = "cffi" }]
wheels = [
  { url = "https://files.example/comma_deps_raylib-6.0.0.1.post115-cp312-abi3-macosx_11_0_arm64.whl", hash = "sha256:01" },
  { url = "https://files.example/comma_deps_raylib-6.0.0.1.post115-cp312-abi3-manylinux_2_28_aarch64.whl", hash = "sha256:02" },
]

[[package]]
name = "cffi"
version = "2.1.1"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/cffi-2.1.1-cp312-cp312-manylinux2014_aarch64.manylinux_2_17_aarch64.whl", hash = "sha256:03" }]

[[package]]
name = "msgq-ipc"
version = "1.1"
source = { virtual = "msgq_repo" }

[package.optional-dependencies]
build = [{ name = "nanobind" }, { name = "scons" }]

[[package]]
name = "nanobind"
version = "3.1.0"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/nanobind-3.1.0-py3-none-any.whl", hash = "sha256:04" }]

[[package]]
name = "openpilot"
version = "0.1.0"
source = { editable = "." }
dependencies = [
  { name = "comma-deps-raylib" },
  { name = "cython" },
  { name = "numpy" },
  { name = "pycapnp" },
  { name = "pyzmq" },
  { name = "scons" },
]

[package.optional-dependencies]
submodules = [{ name = "msgq-ipc" }]
testing = [{ name = "pytest" }]

[[package]]
name = "cython"
version = "3.3.1"
source = { registry = "https://pypi.org/simple" }
wheels = [
  { url = "https://files.example/cython-3.3.1-cp312-cp312-musllinux_1_2_aarch64.whl", hash = "sha256:05" },
  { url = "https://files.example/cython-3.3.1-cp312-cp312-manylinux2014_aarch64.manylinux_2_17_aarch64.manylinux_2_28_aarch64.whl", hash = "sha256:06" },
]

[[package]]
name = "numpy"
version = "2.5.3"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/numpy-2.5.3-cp312-cp312-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl", hash = "sha256:07" }]

[[package]]
name = "pycapnp"
version = "2.1.0"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/pycapnp-2.1.0-cp312-cp312-manylinux_2_28_aarch64.whl", hash = "sha256:08" }]

[[package]]
name = "pytest"
version = "8.0.0"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/pytest-8.0.0-py3-none-any.whl", hash = "sha256:09" }]

[[package]]
name = "pyzmq"
version = "27.2.0"
source = { registry = "https://pypi.org/simple" }
wheels = [
  { url = "https://files.example/pyzmq-27.2.0-cp312-abi3-manylinux_2_26_aarch64.manylinux_2_28_aarch64.whl", hash = "sha256:0a" },
  { url = "https://files.example/pyzmq-27.2.0-cp312-abi3-musllinux_1_2_aarch64.whl", hash = "sha256:0b" },
]

[[package]]
name = "scons"
version = "4.11.1"
source = { registry = "https://pypi.org/simple" }
wheels = [{ url = "https://files.example/scons-4.11.1-py3-none-any.whl", hash = "sha256:0c" }]
'''

# what the comma three's venv has after the 0.11.2 sync (T1 device evidence: numpy 2.5.3, pycapnp 2.1.0)
C3_VENV_0112 = {'numpy': '2.5.3', 'pycapnp': '2.1.0', 'pyzmq': '27.2.0', 'cffi': '2.1.1', 'scons': '4.11.1',
                'comma-deps-raylib': '6.0.0.1.post103', 'cython': '3.2.0'}


def _actions_for(vs, installed, lock=LOCK_V10):
  pkgs = vs.parse_lock_packages(lock, runtime_only=True)
  vs._batch_get_installed_versions = lambda names: {n: installed.get(n) for n in names}
  return pkgs, {a.name: a for a in vs.find_actions(pkgs)}


def test_v10_walk_is_rooted_at_openpilot_not_at_msgq(vs):
  pkgs = vs.parse_lock_packages(LOCK_V10, runtime_only=True)
  assert {'comma-deps-raylib', 'nanobind', 'cython', 'pyzmq', 'numpy', 'scons', 'cffi'} <= set(pkgs)
  assert 'pytest' not in pkgs          # runtime-only: the testing group stays out
  assert len(pkgs) > 5


def test_v10_installs_what_the_0112_venv_lacks_with_the_locked_pins(vs):
  pkgs, acts = _actions_for(vs, C3_VENV_0112)
  assert set(acts) == {'nanobind', 'comma-deps-raylib', 'cython'}
  assert acts['nanobind'].needed_version == '3.1.0' and acts['nanobind'].action == 'install'
  assert acts['comma-deps-raylib'].action == 'upgrade' and acts['comma-deps-raylib'].needed_version == '6.0.0.1.post115'
  assert acts['cython'].wheel_url.endswith('manylinux_2_28_aarch64.whl')      # never the musl wheel listed first
  assert 'musllinux' not in acts['cython'].wheel_url
  assert acts['nanobind'].wheel_hash == '04'                                   # pip checks the lock's sha256


def test_v10_never_touches_pycapnp_or_a_matching_pyzmq(vs):
  _, acts = _actions_for(vs, {**C3_VENV_0112, 'pycapnp': '2.2.2'})
  assert 'pycapnp' not in acts                      # held at 2.1.0 by boot_patch (6 MB/s leak in 2.2.2)
  _, acts = _actions_for(vs, C3_VENV_0112)
  assert 'pyzmq' not in acts                        # same pin as the lock: no reinstall
  _, acts = _actions_for(vs, {**C3_VENV_0112, 'pyzmq': None})
  assert acts['pyzmq'].needed_version == '27.2.0' and 'musllinux' not in acts['pyzmq'].wheel_url


def test_v10_second_run_is_a_no_op(vs, tmp_path):
  installed = dict(C3_VENV_0112)
  _, acts = _actions_for(vs, installed)
  for a in acts.values():
    installed[a.name] = a.needed_version
  _, acts = _actions_for(vs, installed)
  assert acts == {}


class _Run:
  """Records subprocess.run calls; pip installs succeed/fail as scripted."""
  def __init__(self, pip_results):
    self.calls = []
    self.pip_results = list(pip_results)

  def __call__(self, cmd, **kw):
    self.calls.append(cmd)
    if 'pip' in ' '.join(cmd) and 'install' in cmd:
      rc, err = self.pip_results.pop(0)
      return subprocess.CompletedProcess(cmd, rc, '', err)
    return subprocess.CompletedProcess(cmd, 0, '', '')

  def pips(self):
    return [c for c in self.calls if 'install' in c]


def _three_actions(vs):
  _, acts = _actions_for(vs, C3_VENV_0112)
  return list(acts.values())


def test_offline_stops_at_the_first_network_error_and_boot_goes_on(vs, monkeypatch):
  acts = _three_actions(vs)
  run = _Run([(1, "WARNING: Retrying ... Failed to establish a new connection: [Errno -3] Temporary failure in name resolution")])
  monkeypatch.setattr(vs.subprocess, 'run', run)
  res = vs.install_packages(acts)
  assert res['offline'] is True
  assert len(run.pips()) == 1                              # no retries storm: the rest was not even tried
  assert len(res['failed']) == 1 and len(res['skipped']) == len(acts) - 1
  assert all(s['reason'] == 'offline' for s in res['skipped'])
  # the root fs is re-sealed whatever happened, and the pip call is bounded
  assert run.calls[-1][:4] == ['sudo', 'mount', '-o', 'remount,ro']
  assert '--timeout' in run.pips()[0] and '--retries' in run.pips()[0]


def test_a_non_network_failure_does_not_stop_the_other_packages(vs, monkeypatch):
  acts = _three_actions(vs)
  run = _Run([(1, "ERROR: THESE PACKAGES DO NOT MATCH THE HASHES"), (0, ''), (0, '')])
  monkeypatch.setattr(vs.subprocess, 'run', run)
  res = vs.install_packages(acts)
  assert 'offline' not in res and len(run.pips()) == 3
  assert len(res['failed']) == 1 and len(res['installed']) == 2


def test_root_fs_is_resealed_even_if_the_install_loop_raises(vs, monkeypatch):
  acts = _three_actions(vs)
  run = _Run([])
  def boom(act):
    raise RuntimeError('bug')
  monkeypatch.setattr(vs, '_pip_spec', boom)
  monkeypatch.setattr(vs.subprocess, 'run', run)
  res = vs.install_packages(acts)          # per-package errors are caught and recorded
  assert len(res['failed']) == 3
  assert run.calls[-1][:4] == ['sudo', 'mount', '-o', 'remount,ro']


def test_offline_run_is_not_cached_so_the_next_boot_retries(vs, tmp_path, monkeypatch):
  site = tmp_path / 'site'
  site.mkdir()
  vs.VENV_SITE = str(site)
  (tmp_path / 'uv.lock').write_text(LOCK_V10)
  vs.LOCAL_LOCK = str(tmp_path / 'uv.lock')
  vs._batch_get_installed_versions = lambda names: {n: C3_VENV_0112.get(n) for n in names}
  monkeypatch.setattr(vs.subprocess, 'run', _Run([(1, 'Network is unreachable')]))
  res = vs.ensure_venv(runtime_only=True)
  assert res['synced'] is False and res['offline'] is True
  assert not os.path.exists(vs.HASH_CACHE)



# --- the submodules' own dependencies -----------------------------------------------------------
# openpilot's optional `submodules` group holds the workspace packages (no wheel: built or imported from
# the tree). Upstream installs the group on the device; what they depend on (eigen for rednose, ...) is
# reachable only through it.

def _wheel_pkg(name, deps=()):
  d = f"dependencies = [{', '.join(f'{{ name = \"{n}\" }}' for n in deps)}]\n" if deps else ''
  return (f'\n[[package]]\nname = "{name}"\nversion = "1.0"\n{d}'
          f'wheels = [{{ url = "https://files.example/{name.replace("-", "_")}-1.0-py3-none-any.whl", hash = "sha256:ee" }}]\n')


def _workspace_pkg(name, deps):
  return (f'\n[[package]]\nname = "{name}"\nversion = "0.1"\nsource = {{ editable = "{name}_repo" }}\n'
          f"dependencies = [{', '.join(f'{{ name = \"{n}\" }}' for n in deps)}]\n")


SUBMODULE_GROUP = 'submodules = [{ name = "msgq-ipc" }, { name = "opendbc" }, { name = "rednose" }]'
LOCK_V10_SUBMODULES = (LOCK_V10.replace('submodules = [{ name = "msgq-ipc" }]', SUBMODULE_GROUP)
                       + _workspace_pkg('opendbc', ['pycryptodome'])
                       + _workspace_pkg('rednose', ['comma-deps-eigen', 'sympy'])
                       + _wheel_pkg('pycryptodome') + _wheel_pkg('comma-deps-eigen')
                       + _wheel_pkg('sympy', ['mpmath']) + _wheel_pkg('mpmath'))
SUBMODULE_DEPS = {'pycryptodome', 'comma-deps-eigen', 'sympy', 'mpmath'}


def test_v10_walk_follows_the_dependencies_of_the_submodules_group(vs):
  assert SUBMODULE_GROUP in LOCK_V10_SUBMODULES
  pkgs = vs.parse_lock_packages(LOCK_V10_SUBMODULES, runtime_only=True)
  assert SUBMODULE_DEPS | {'nanobind'} <= set(pkgs)
  assert 'pytest' not in pkgs                                  # testing group still out


def test_v10_workspace_packages_are_neither_installed_nor_shipped(vs):
  _, acts = _actions_for(vs, C3_VENV_0112, LOCK_V10_SUBMODULES)
  assert SUBMODULE_DEPS <= set(acts)
  listed = {w['name'] for w in vs.list_wheels(LOCK_V10_SUBMODULES)}
  assert SUBMODULE_DEPS <= listed
  assert not {'msgq-ipc', 'opendbc', 'rednose', 'openpilot'} & (listed | set(acts))


def test_0112_submodules_group_is_not_followed(vs):
  """0.11.2 has the group too (with `msgq`, not `msgq-ipc`): its selection stays as released."""
  lock = LOCK_V10_SUBMODULES.replace('{ name = "msgq-ipc" }, ', '{ name = "msgq" }, ') + _workspace_pkg('msgq', [])
  pkgs = vs.parse_lock_packages(lock, runtime_only=True)
  assert not (SUBMODULE_DEPS - {'comma-deps-eigen'}) & set(pkgs)
  assert not {'msgq', 'opendbc', 'rednose', 'comma-deps-eigen'} & set(pkgs)


# --- one pin: uv.lock, COD's requirements.txt and the plugins' install.sh agree on pyzmq ----------

CAT = __import__('pathlib').Path(__file__).resolve().parents[4] / 'catpilot'
COD = __import__('pathlib').Path(__file__).resolve().parents[4] / 'connect-on-device'


def _lock_pin(lock_text, name):
  import tomllib
  return next(p['version'] for p in tomllib.loads(lock_text)['package'] if p['name'] == name)


@pytest.mark.skipif(not (CAT / 'uv.lock').is_file(), reason='sibling catpilot checkout not found')
def test_real_v10_lock_is_walked_and_yields_the_expected_pins(vs):
  text = (CAT / 'uv.lock').read_text()
  pkgs = vs.parse_lock_packages(text, runtime_only=True)
  for name in ('pyzmq', 'nanobind', 'comma-deps-raylib', 'cython', 'numpy', 'comma-deps-libusb', 'scons'):
    assert name in pkgs, name
    assert pkgs[name].wheel_url, f'{name} has no wheel the C3 can use'
  assert pkgs['pyzmq'].version == _lock_pin(text, 'pyzmq')
  assert pkgs['nanobind'].wheel_url.endswith('py3-none-any.whl')
  assert pkgs['comma-deps-raylib'].version.endswith('post115')
  assert pkgs['pycapnp'].version == '2.1.0'


@pytest.mark.skipif(not ((CAT / 'uv.lock').is_file() and (COD / 'requirements.txt').is_file()),
                    reason='sibling catpilot / connect-on-device checkouts not found')
def test_pyzmq_pin_is_the_same_in_the_lock_and_in_cods_requirements():
  import re
  lock = _lock_pin((CAT / 'uv.lock').read_text(), 'pyzmq')
  cod = re.search(r'^pyzmq==([\w.]+)\s*$', (COD / 'requirements.txt').read_text(), re.M).group(1)
  assert lock == cod, f'uv.lock pins pyzmq {lock}, COD requirements.txt {cod}: they would reinstall each other every boot'


@pytest.mark.skipif(not (CAT / 'uv.lock').is_file(), reason='sibling catpilot checkout not found')
def test_install_sh_reads_its_pyzmq_pin_from_the_lock():
  repo = __import__('pathlib').Path(__file__).resolve().parents[3]
  out = subprocess.run(['bash', '-c', f'warn(){{ :; }}; log(){{ :; }}; source "{repo}/install.d/pyzmq_check.sh"; '
                       f'pyzmq_locked_version "{CAT}/uv.lock"'], capture_output=True, text=True, timeout=30)
  assert out.stdout.strip() == _lock_pin((CAT / 'uv.lock').read_text(), 'pyzmq')


# --- the release payload: wheels next to uv.lock, used when their sha256 is the lock's ----------------

def _sha(data: bytes) -> str:
  import hashlib
  return hashlib.sha256(data).hexdigest()


def _fname(name, version):
  return f"{name.replace('-', '_')}-{version}-cp312-abi3-manylinux_2_28_aarch64.whl"


def _release_lock(pins):
  """A uv.lock whose wheels really hash to their (fake) content, so a payload can satisfy it."""
  deps = ', '.join(f'{{ name = "{n}" }}' for n in pins)
  text = f'version = 1\n\n[[package]]\nname = "openpilot"\nversion = "0.1.0"\ndependencies = [{deps}]\n'
  for n, v in pins.items():
    f = _fname(n, v)
    text += (f'\n[[package]]\nname = "{n}"\nversion = "{v}"\n'
             f'wheels = [{{ url = "https://files.example/{f}", hash = "sha256:{_sha(f.encode())}" }}]\n')
  return text


PINS = {'cython': '3.3.1', 'nanobind': '3.1.0', 'numpy': '2.5.3', 'pycapnp': '2.1.0', 'pyzmq': '27.2.0'}


@pytest.fixture
def release(vs, tmp_path, monkeypatch):
  """An openpilot tree with a release uv.lock, a stock-like venv (nothing installed) and recorded commands."""
  site = tmp_path / 'site'
  site.mkdir()
  vs.VENV_SITE = str(site)
  (tmp_path / 'uv.lock').write_text(_release_lock(PINS))
  vs.LOCAL_LOCK = str(tmp_path / 'uv.lock')
  vs._batch_get_installed_versions = lambda names: {n: None for n in names}

  class Release:
    wheels = tmp_path / 'payload' / 'wheels'

    def add(self, *names, damaged=False):
      self.wheels.mkdir(parents=True, exist_ok=True)
      for n in names:
        f = _fname(n, PINS[n])
        (self.wheels / f).write_bytes(b'damaged' if damaged else f.encode())

    def sync(self, offline=False):
      calls = []
      def run(cmd, **kw):
        calls.append(cmd)
        if offline and 'install' in cmd and cmd[-1].startswith('https://'):
          return subprocess.CompletedProcess(cmd, 1, '', 'Temporary failure in name resolution')
        return subprocess.CompletedProcess(cmd, 0, '', '')
      monkeypatch.setattr(vs.subprocess, 'run', run)
      self.calls = calls
      return vs.ensure_venv(runtime_only=True)

    def specs(self):
      return {c[-1].split('#')[0].rsplit('/', 1)[-1].split('-')[0]: c[-1] for c in self.calls if 'install' in c}

  return Release()


def test_a_full_payload_syncs_without_any_network(release):
  release.add('cython', 'nanobind', 'numpy', 'pyzmq')
  res = release.sync(offline=True)
  assert res['synced'] is True and res['failed'] == []
  specs = release.specs()
  assert set(specs) == {'cython', 'nanobind', 'numpy', 'pyzmq'}        # pycapnp stays boot_patch's
  for name, spec in specs.items():
    f = _fname(name, PINS[name])
    assert spec == f'{(release.wheels / f).as_uri()}#sha256={_sha(f.encode())}'   # pip checks it again
  pips = [c for c in release.calls if 'install' in c]
  assert all('--no-index' in c and '--no-deps' in c for c in pips)
  assert release.calls[-1][:4] == ['sudo', 'mount', '-o', 'remount,ro']


def test_a_payload_wheel_with_another_sha_comes_from_the_network(release):
  release.add('cython', 'nanobind', 'pyzmq')
  release.add('numpy', damaged=True)
  assert release.sync()['synced'] is True
  specs = release.specs()
  assert specs['numpy'] == f"https://files.example/{_fname('numpy', '2.5.3')}#sha256={_sha(_fname('numpy', '2.5.3').encode())}"
  assert specs['cython'].startswith('file://')


def test_offline_every_payload_wheel_still_installs_after_a_missing_one(release):
  release.add('nanobind', 'pyzmq')              # cython (first) and numpy (third) need the network
  res = release.sync(offline=True)
  assert res['synced'] is False and res['offline'] is True
  assert sorted(p['name'] for p in res['installed']) == ['nanobind', 'pyzmq']
  assert len(res['failed']) == 1 and len(res['skipped']) == 1
  assert {p['name'] for p in res['failed'] + res['skipped']} == {'cython', 'numpy'}
  assert len([c for c in release.calls if c[-1].startswith('https://')]) == 1   # one network attempt, no storm


def test_without_a_payload_directory_the_commands_are_as_before(release, vs):
  release.sync()
  pips = [c for c in release.calls if 'install' in c]
  assert len(pips) == 4
  for cmd in pips:
    assert cmd[:-1] == ['sudo', '-E', vs.VENV_PIP, 'install', '--disable-pip-version-check',
                        '--no-deps', '--no-cache-dir', '--timeout', '15', '--retries', '1', '-q']
    assert cmd[-1].startswith('https://files.example/') and '#sha256=' in cmd[-1]


def test_payload_file_of_a_percent_encoded_url(vs, tmp_path):
  (tmp_path / 'a-1+x-py3-none-any.whl').write_bytes(b'w')
  url = 'https://files.example/a-1%2Bx-py3-none-any.whl'
  assert vs.wheel_filename(url) == 'a-1+x-py3-none-any.whl'
  assert vs.payload_wheel(str(tmp_path), url, _sha(b'w')) == str(tmp_path / 'a-1+x-py3-none-any.whl')
  assert vs.payload_wheel(str(tmp_path), url, '') == ''            # nothing to trust it by


# --- the script's two query modes, run as boot_patch.sh, install.sh and the release builder run it ----

def _cli(tmp_path, *args):
  env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'OPENPILOT_DIR')}
  script = os.path.join(_PLUGINS_DIR, 'c3_compat', 'venv_sync.py')
  return subprocess.run([sys.executable, script, *args], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=60)


def test_payload_wheel_query(tmp_path):
  lock = tmp_path / 'uv.lock'
  lock.write_text(_release_lock(PINS))
  wheels = tmp_path / 'payload' / 'wheels'
  query = ('--payload-wheel', 'pycapnp==2.1.0', '--lock', str(lock))
  assert _cli(tmp_path, *query).stdout == ''                      # no payload
  wheels.mkdir(parents=True)
  whl = wheels / _fname('pycapnp', '2.1.0')
  whl.write_bytes(b'damaged')
  assert _cli(tmp_path, *query).stdout == ''                      # wrong sha
  whl.write_bytes(whl.name.encode())
  r = _cli(tmp_path, *query)
  assert r.stdout == f'{whl}\n' and r.returncode == 0             # nothing but the path on stdout
  r = _cli(tmp_path, '--payload-wheel', 'pycapnp==2.2.2', '--lock', str(lock))
  assert r.stdout == '' and r.returncode == 0
  r = _cli(tmp_path, '--payload-wheel', 'pycapnp==2.1.0', '--lock', str(tmp_path / 'missing' / 'uv.lock'))
  assert r.stdout == '' and r.returncode == 0


def test_list_wheels_prints_what_a_c3_needs_as_json(tmp_path):
  import json
  (tmp_path / 'uv.lock').write_text(LOCK_V10)
  r = _cli(tmp_path, '--list-wheels', '--lock', str(tmp_path / 'uv.lock'))
  assert r.returncode == 0, r.stderr
  wheels = json.loads(r.stdout)
  assert all(set(w) == {'name', 'version', 'url', 'sha256'} for w in wheels)
  by = {w['name']: w for w in wheels}
  assert [w['name'] for w in wheels] == sorted(by)
  assert set(by) == {'cffi', 'comma-deps-raylib', 'cython', 'nanobind', 'numpy', 'pycapnp', 'pyzmq', 'scons'}
  assert by['pycapnp']['version'] == '2.1.0' and by['pycapnp']['sha256'] == '08'
  assert 'musllinux' not in by['cython']['url']
  assert not (tmp_path / 'payload').exists()                      # a query, nothing else


@pytest.mark.parametrize('lock', [
  LOCK_V10.replace('version = "2.1.0"\nsource', 'version = "2.2.2"\nsource'),   # lock moved off the C3's pycapnp
  LOCK_V10.replace('hash = "sha256:07"', 'hash = ""'),                            # a wheel nothing can check
], ids=['other-pycapnp', 'no-hash'])
def test_list_wheels_fails_rather_than_print_an_incomplete_list(tmp_path, lock):
  assert lock != LOCK_V10
  (tmp_path / 'uv.lock').write_text(lock)
  r = _cli(tmp_path, '--list-wheels', '--lock', str(tmp_path / 'uv.lock'))
  assert r.returncode == 1 and r.stdout == '' and r.stderr


def test_boot_patch_pins_the_same_pycapnp_as_the_wheel_list(vs):
  text = open(os.path.join(_PLUGINS_DIR, 'c3_compat', 'boot_patch.sh')).read()
  assert f'pycapnp=={vs.PYCAPNP_VERSION}' in text and f"!= '{vs.PYCAPNP_VERSION}'" in text


@pytest.mark.skipif(not (CAT / 'uv.lock').is_file(), reason='sibling catpilot checkout not found')
def test_real_v10_lock_lists_its_wheels(tmp_path):
  import json
  r = _cli(tmp_path, '--list-wheels', '--lock', str(CAT / 'uv.lock'))
  assert r.returncode == 0, r.stderr
  by = {w['name']: w for w in json.loads(r.stdout)}
  for name in ('pycapnp', 'pyzmq', 'nanobind', 'comma-deps-raylib', 'cython', 'numpy', 'comma-deps-libusb', 'scons'):
    assert name in by, name
  assert all(len(w['sha256']) == 64 and w['url'].endswith('.whl') for w in by.values())
  assert by['pycapnp']['version'] == '2.1.0'


@pytest.mark.skipif(not (CAT / 'uv.lock').is_file(), reason='sibling catpilot checkout not found')
def test_real_v10_lock_covers_every_submodule_dependency(vs):
  import tomllib
  text = (CAT / 'uv.lock').read_text()
  lock = {p['name']: p for p in tomllib.loads(text)['package']}
  group = [d['name'] for d in lock['openpilot']['optional-dependencies']['submodules']]
  wanted = {d['name'] for n in group for d in lock[n].get('dependencies', []) if vs._marker_applies_to_c3(d.get('marker', ''))}
  assert 'comma-deps-eigen' in wanted
  listed = {w['name'] for w in vs.list_wheels(text)}
  workspace = {n for n, p in lock.items() if 'registry' not in p.get('source', {})}
  assert wanted - workspace <= listed, sorted(wanted - workspace - listed)
  assert not workspace & listed
