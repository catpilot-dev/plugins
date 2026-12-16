"""Every plugin manifest against the catpilot tree for openpilot 1.0 (the sibling checkout).

Guards the rebase anti-goal "no silently inert plugin": a plugin.json that the registry would
reject (version window), or that registers a hook name nothing calls, loads fine and does nothing.
Skipped when the sibling catpilot checkout is not present.
"""
import ast
import json
import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
PLUGINS = REPO / 'plugins'
CAT = REPO.parent / 'catpilot'
CAT_OP = CAT / 'openpilot'
MANIFEST_PY = CAT_OP / 'selfdrive' / 'plugins' / 'manifest.py'

if not MANIFEST_PY.is_file():
  pytest.skip(f'sibling catpilot checkout not found at {CAT}', allow_module_level=True)

# c3_compat is retargeted to 1.0 separately (T4); every other plugin must be ready now.
V1_PLUGINS = sorted(p.name for p in PLUGINS.iterdir() if (p / 'plugin.json').is_file() and p.name != 'c3_compat')
ALL_PLUGINS = sorted(p.name for p in PLUGINS.iterdir() if (p / 'plugin.json').is_file())
CALL_RE = re.compile(r"""(?:hooks\.run|hook_allows)\(\s*['"]([a-z0-9_.]+)['"]""")


def _manifest(pid):
  return json.loads((PLUGINS / pid / 'plugin.json').read_text())


def _call_sites():
  names = set()
  roots = [CAT_OP / 'selfdrive', CAT_OP / 'system', CAT_OP / 'common', PLUGINS]
  for root in roots:
    for f in root.rglob('*.py'):
      if '.venv' in f.parts or 'tests' in f.parts or '__pycache__' in f.parts:
        continue
      names.update(CALL_RE.findall(f.read_text(errors='ignore')))
  return names


@pytest.fixture(scope='module')
def check_compatibility():
  import importlib.util
  try:
    spec = importlib.util.spec_from_file_location('catpilot_manifest_v10', MANIFEST_PY)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
  except Exception as e:  # pragma: no cover - needs the catpilot import graph
    pytest.skip(f'catpilot manifest module not importable: {e}')
  assert mod.OPENPILOT_VERSION == '1.0'
  return mod.check_compatibility


@pytest.mark.parametrize('pid', V1_PLUGINS)
def test_registry_accepts_the_plugin_on_openpilot_1_0(pid, check_compatibility):
  m = _manifest(pid)
  # device_filter is a separate gate (this runs on a PC): test the openpilot version window only
  m = {k: v for k, v in m.items() if k != 'device_filter'}
  assert check_compatibility(m), f'{pid}: min/max_openpilot exclude openpilot 1.0'
  assert m['version'] == '1.0.0'
  assert m.get('min_openpilot') == '1.0.0' and m.get('max_openpilot') == '1.0.99'


@pytest.mark.parametrize('pid', V1_PLUGINS)
def test_manifest_has_no_stale_bounds_for_old_openpilot(pid):
  s = (PLUGINS / pid / 'plugin.json').read_text()
  assert '0.11' not in s and '0.10' not in s


@pytest.mark.parametrize('pid', ALL_PLUGINS)
def test_every_registered_hook_has_a_call_site(pid):
  sites = _call_sites()
  for hook in _manifest(pid).get('hooks', {}):
    assert hook in sites, f'{pid}: hook {hook!r} has no call site in catpilot 1.0 or the plugins (silently inert)'


@pytest.mark.parametrize('pid', ALL_PLUGINS)
def test_every_registered_hook_function_exists(pid):
  for hook, spec in _manifest(pid).get('hooks', {}).items():
    module = PLUGINS / pid / (spec['module'].replace('.', '/') + '.py')
    pkg = PLUGINS / pid / spec['module'].replace('.', '/') / '__init__.py'
    f = module if module.is_file() else pkg
    assert f.is_file(), f'{pid}: {hook} -> missing module {spec["module"]}'
    tree = ast.parse(f.read_text())
    names = {n.name for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
    assert spec['function'] in names, f'{pid}: {hook} -> {spec["module"]}.{spec["function"]} not defined'


def test_removed_hook_is_not_registered_anywhere():
  for pid in ALL_PLUGINS:
    assert 'ui.onroad_exp_button' not in _manifest(pid).get('hooks', {})
