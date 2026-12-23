"""Regression tests for model_download.py PR ingestion.

Covers add_model_from_pr's dedup path, which referenced an undefined
`registry` name (a latent NameError) until it was loaded explicitly.
"""
import hashlib
import importlib
from unittest.mock import patch, MagicMock

import pytest

# model_download imports `requests` at module scope; auto-skip where the
# dependency isn't installed (same convention as the openpilot/opendbc-gated
# tests in this repo).
try:
  md = importlib.import_module('plugins.model_selector.model_download')
except ImportError:
  pytest.skip('requests not available', allow_module_level=True)


def _fake_pr(**over):
  pr = {
    'title': 'New driving model',
    'merge_commit_sha': 'a' * 40,
    'merged_at': '2025-12-01T00:00:00Z',
    'head': {'sha': 'b' * 40},
  }
  pr.update(over)
  return pr


def test_add_from_pr_reaches_registry_without_nameerror():
  # The dedup loop over the registry must not raise NameError when the
  # registry has no matching PR entry.
  resp = MagicMock()
  resp.json.return_value = _fake_pr()
  resp.raise_for_status.return_value = None
  with patch.object(md.requests, 'get', return_value=resp), \
       patch.object(md, 'load_registry', return_value=({}, {})) as load_reg, \
       patch.object(md, 'add_model_to_registry', return_value=0) as add_reg:
    rc = md.add_model_from_pr(36849, model_type='driving')
  assert rc == 0
  load_reg.assert_called_once()
  # brand-new PR -> id derived from title + PR number
  assert add_reg.call_args.kwargs['model_id'] == 'new_driving_model_36849'
  assert add_reg.call_args.kwargs['commit'] == 'b' * 40  # head sha, not merge


def test_add_from_pr_dedups_to_existing_entry():
  # An existing registry entry from the same PR is reused as the model_id.
  resp = MagicMock()
  resp.json.return_value = _fake_pr()
  resp.raise_for_status.return_value = None
  existing = {'old_name_36849': {'pr': '#36849'}}
  with patch.object(md.requests, 'get', return_value=resp), \
       patch.object(md, 'load_registry', return_value=(existing, {})), \
       patch.object(md, 'add_model_to_registry', return_value=0) as add_reg:
    md.add_model_from_pr(36849, model_type='driving')
  assert add_reg.call_args.kwargs['model_id'] == 'old_name_36849'


def test_add_from_pr_dm_type_checks_dm_registry():
  # For a dm model the dedup must scan the dm sub-registry, not driving.
  resp = MagicMock()
  resp.json.return_value = _fake_pr()
  resp.raise_for_status.return_value = None
  driving = {'driving_36849': {'pr': '#36849'}}   # must be ignored for dm
  dm = {'dm_36849': {'pr': '#36849'}}
  with patch.object(md.requests, 'get', return_value=resp), \
       patch.object(md, 'load_registry', return_value=(driving, dm)), \
       patch.object(md, 'add_model_to_registry', return_value=0) as add_reg:
    md.add_model_from_pr(36849, model_type='dm')
  assert add_reg.call_args.kwargs['model_id'] == 'dm_36849'


def test_add_from_pr_unmerged_returns_error():
  resp = MagicMock()
  resp.json.return_value = _fake_pr(merge_commit_sha=None)
  resp.raise_for_status.return_value = None
  with patch.object(md.requests, 'get', return_value=resp), \
       patch.object(md, 'add_model_to_registry') as add_reg:
    rc = md.add_model_from_pr(36849)
  assert rc == 1
  add_reg.assert_not_called()


import json


@pytest.fixture
def dl_env(tmp_path, monkeypatch):
  """Point catalog + install dirs at tmp_path for the download/check paths."""
  import plugins.model_selector.catalog as cat
  version_h = tmp_path / 'version.h'
  version_h.write_text('#define COMMA_VERSION "0.11.2"\n')
  monkeypatch.setattr(cat, 'VERSION_H', version_h)
  monkeypatch.setattr(cat, 'CATALOG_FILE', tmp_path / 'catalog.json')
  monkeypatch.setattr(cat, 'UNLOCK_MARKER', tmp_path / '.unlocked')
  (tmp_path / 'catalog.json').write_text(json.dumps({
    'driving': [{'id': 'good_model', 'name': 'Good', 'date': '2025-10-20',
                 'commit': 'c' * 40,
                 'files': ['driving_supercombo.onnx'],
                 'verified_on': ['0.11.2']},
                {'id': 'stock_0.11.2', 'name': 'Release default', 'date': '2026-10-14',
                 'source': 'shipped', 'sha256': hashlib.sha256(b'shipped-onnx').hexdigest(), 'size': 12,
                 'verified_on': ['0.11.2'], 'baseline_for': ['0.11.2']}],
    'dm': [],
  }))
  data = json.loads((tmp_path / 'catalog.json').read_text())
  for pid, verified in (('pop_supercombo_37727', []), ('pop_verified', ['0.11.2'])):
    data['driving'].append({
      'id': pid, 'name': 'Pop', 'date': '2026-10-01', 'source': 'converted',
      'converted_from': {'commit': 'a' * 40, 'vision': 'v.onnx', 'policy': 'p.onnx'},
      'files': [{'name': 'driving_supercombo.onnx', 'url': 'https://example.invalid/pop.onnx',
                 'sha256': hashlib.sha256(b'pop-bytes').hexdigest(), 'size': 9}],
      'verified_on': verified})
  (tmp_path / 'catalog.json').write_text(json.dumps(data))
  (tmp_path / 'models' / 'driving').mkdir(parents=True)
  (tmp_path / 'models' / 'dm').mkdir(parents=True)
  monkeypatch.setattr(md, 'BASE_DATA_DIR', tmp_path)
  return tmp_path, cat


def fake_http(monkeypatch, body):
  class Resp:
    headers = {}
    def raise_for_status(self): pass
    def iter_content(self, chunk_size=None): yield body
  monkeypatch.setattr(md.requests, 'get', lambda *a, **k: Resp())


class TestDirectDownload:
  def test_unlocked_download_finds_untested_catalog_entry(self, dl_env, monkeypatch, capsys):
    _, cat = dl_env; cat.UNLOCK_MARKER.write_text('')
    fake_http(monkeypatch, b'pop-bytes')
    assert md.download_model(md.ModelType.DRIVING, 'pop_supercombo_37727') == 0
    d = dl_env[0] / 'models' / 'driving' / 'pop_supercombo_37727'
    info = json.loads((d / 'model_info.json').read_text())
    assert info['source'] == 'converted' and info['sha256'] == hashlib.sha256(b'pop-bytes').hexdigest()
    assert info['converted_from']['commit'] and info['commit'] == 'a' * 40
    assert (d / 'driving_supercombo.onnx').read_bytes() == b'pop-bytes'
    assert not list(d.glob('*.part'))

  def test_locked_download_still_refuses_untested_entry(self, dl_env, capsys):
    assert md.download_model(md.ModelType.DRIVING, 'pop_supercombo_37727') == 1
    assert 'not a tested model' in capsys.readouterr().out

  def test_verified_converted_entry_downloads_without_unlock(self, dl_env, monkeypatch):
    fake_http(monkeypatch, b'pop-bytes')
    assert md.download_model(md.ModelType.DRIVING, 'pop_verified') == 0

  def test_sha256_mismatch_refuses_and_leaves_no_file(self, dl_env, monkeypatch, capsys):
    fake_http(monkeypatch, b'tampered!')
    assert md.download_model(md.ModelType.DRIVING, 'pop_verified') == 1
    d = dl_env[0] / 'models' / 'driving' / 'pop_verified'
    assert not (d / 'driving_supercombo.onnx').exists() and not list(d.glob('*.part'))
    assert 'sha256 mismatch' in capsys.readouterr().out

  def test_size_mismatch_refuses(self, dl_env, monkeypatch, capsys):
    fake_http(monkeypatch, b'short')
    assert md.download_model(md.ModelType.DRIVING, 'pop_verified') == 1
    d = dl_env[0] / 'models' / 'driving' / 'pop_verified'
    assert not (d / 'driving_supercombo.onnx').exists() and not list(d.glob('*.part'))
    assert 'size mismatch' in capsys.readouterr().out

  def test_interrupted_download_leaves_no_model(self, dl_env, monkeypatch):
    def boom(*a, **k): raise ConnectionError('cut')
    monkeypatch.setattr(md.requests, 'get', boom)
    assert md.download_model(md.ModelType.DRIVING, 'pop_verified') == 1
    d = dl_env[0] / 'models' / 'driving' / 'pop_verified'
    assert not (d / 'driving_supercombo.onnx').exists()

  def test_midstream_failure_leaves_no_part_or_model(self, dl_env, monkeypatch):
    class Resp:
      def raise_for_status(self): pass
      def iter_content(self, chunk_size=None):
        yield b'pop'
        raise ConnectionError('cut')
    monkeypatch.setattr(md.requests, 'get', lambda *a, **k: Resp())
    assert md.download_model(md.ModelType.DRIVING, 'pop_verified') == 1
    d = dl_env[0] / 'models' / 'driving' / 'pop_verified'
    assert not list(d.glob('*.part')) and not (d / 'driving_supercombo.onnx').exists()

  def test_failed_download_is_offered_again_by_check_updates(self, dl_env, monkeypatch, capsys):
    fake_http(monkeypatch, b'tampered!')
    assert md.download_model(md.ModelType.DRIVING, 'pop_verified') == 1
    capsys.readouterr()
    md.check_updates()
    ids = {m['id'] for m in json.loads(capsys.readouterr().out)['driving']}
    assert 'pop_verified' in ids

  def test_download_killed_midstream_is_offered_again(self, dl_env, capsys):
    # A reboot or power cut mid-stream skips every cleanup path: the directory
    # holds only the .part file and no model_info.json, so it is not installed.
    d = dl_env[0] / 'models' / 'driving' / 'pop_verified'
    d.mkdir()
    (d / 'driving_supercombo.onnx.part').write_bytes(b'pop')
    md.check_updates()
    ids = {m['id'] for m in json.loads(capsys.readouterr().out)['driving']}
    assert 'pop_verified' in ids

  def test_check_updates_offers_verified_converted_entry(self, dl_env, capsys):
    md.check_updates()
    ids = {m['id'] for m in json.loads(capsys.readouterr().out)['driving']}
    assert 'pop_verified' in ids and 'pop_supercombo_37727' not in ids


class TestCheckUpdates:
  def test_offers_verified_uninstalled(self, dl_env, capsys):
    md.check_updates()
    out = json.loads(capsys.readouterr().out)
    # 'stock_0.11.2' is a shipped entry: download_model always refuses it (no
    # commit/files, it's imported from disk by import_stock, not downloaded),
    # so it must never be offered even though it is verified and uninstalled.
    assert [m['id'] for m in out['driving']] == ['good_model', 'pop_verified']
    assert out['total'] == 2
    assert out['version'] == '0.11.2'
    # verified_total still counts the shipped entry: it answers "does this
    # openpilot version have any tested models at all".
    assert out['verified_total'] == 3

  def test_shipped_entry_never_offered_even_when_never_installed(self, dl_env, capsys):
    # A device that has swapped models away from stock never has the shipped
    # entry's directory under models/driving/ (import_stock only runs while
    # no swap has ever happened) — it must not show up as "available" forever.
    md.check_updates()
    out = json.loads(capsys.readouterr().out)
    assert 'stock_0.11.2' not in {m['id'] for m in out['driving']}

  def test_skips_installed(self, dl_env, capsys):
    tmp_path, _ = dl_env
    for mid in ('good_model', 'pop_verified'):
      d = tmp_path / 'models' / 'driving' / mid
      d.mkdir()
      (d / 'model_info.json').write_text('{}')
    md.check_updates()
    out = json.loads(capsys.readouterr().out)
    # good_model is now installed and stock_0.11.2 is shipped (never offered):
    # nothing left to offer, but verified_total still counts both.
    assert out['driving'] == []
    assert out['verified_total'] == 3

  def test_entries_carry_type(self, dl_env, capsys):
    md.check_updates()
    out = json.loads(capsys.readouterr().out)
    assert all(m['type'] == 'driving' for m in out['driving'])

  def test_unknown_version_offers_nothing(self, dl_env, capsys):
    tmp_path, cat = dl_env
    cat.VERSION_H.write_text('#define COMMA_VERSION "9.9.9"\n')
    md.check_updates()
    out = json.loads(capsys.readouterr().out)
    assert out['total'] == 0
    assert out['verified_total'] == 0


class TestDownloadGate:
  def test_refuses_uncatalogued(self, dl_env, capsys):
    assert md.download_model(md.ModelType.DRIVING, 'mystery_model') == 1
    assert 'not a tested model' in capsys.readouterr().out

  def test_refuses_shipped_entry(self, dl_env, capsys):
    assert md.download_model(md.ModelType.DRIVING, 'stock_0.11.2') == 1
    assert 'imported from disk' in capsys.readouterr().out

  def test_allow_untested_bypasses_the_gate(self, dl_env, capsys):
    # Gate passes, then the registry lookup fails — proving the gate was not
    # what stopped it.
    assert md.download_model(md.ModelType.DRIVING, 'mystery_model', allow_untested=True) == 1
    out = capsys.readouterr().out
    assert 'not a tested model' not in out and 'not found' in out

  def test_unlock_marker_bypasses_the_gate(self, dl_env, capsys):
    _, cat = dl_env
    cat.UNLOCK_MARKER.write_text('')
    assert md.download_model(md.ModelType.DRIVING, 'mystery_model') == 1
    out = capsys.readouterr().out
    assert 'not a tested model' not in out and 'not found' in out

  def test_verified_model_downloads_from_catalog_metadata(self, dl_env, monkeypatch, capsys):
    calls = []
    monkeypatch.setattr(md, 'download_file', lambda url, dest, desc=None: calls.append(url))
    assert md.download_model(md.ModelType.DRIVING, 'good_model') == 0
    assert len(calls) == 1
    assert all(('c' * 40) in url for url in calls)


class TestCompatibilityHeuristicSuperseded:
  """Curation strictly supersedes the pre-desire_pulse date heuristic: a
  catalogued entry is maintainer-test-driven and must not be vetoed by the
  date rule. The registry (non-catalogued, maintainer-add-a-model) path keeps
  running the heuristic since nothing has verified those entries."""

  def test_catalogued_entry_predating_the_cutoff_still_downloads(self, dl_env, monkeypatch, capsys):
    tmp_path, cat = dl_env
    data = json.loads(cat.CATALOG_FILE.read_text())
    data['driving'].append({
      'id': 'old_but_catalogued', 'name': 'Old But Catalogued', 'date': '2025-01-01',
      'commit': 'd' * 40, 'files': ['driving_supercombo.onnx'],
      'verified_on': ['0.11.2'],
    })
    cat.CATALOG_FILE.write_text(json.dumps(data))

    calls = []
    monkeypatch.setattr(md, 'download_file', lambda url, dest, desc=None: calls.append(url))
    assert md.download_model(md.ModelType.DRIVING, 'old_but_catalogued') == 0
    assert len(calls) == 1
    assert all(('d' * 40) in url for url in calls)

  def test_registry_path_still_blocks_pre_desire_pulse_noninteractive(self, dl_env, monkeypatch, capsys):
    import types
    _, cat = dl_env
    # Bypass the catalog gate (this id is not in the catalog at all) so the
    # registry lookup is reached — the existing maintainer escape hatch.
    cat.UNLOCK_MARKER.write_text('')
    monkeypatch.setattr(md, 'load_registry', lambda: (
      {'old_registry_model': {
        'name': 'Old Registry Model', 'commit': 'e' * 40, 'date': '2025-01-01',
        'files': ['driving_vision.onnx', 'driving_policy.onnx'],
      }}, {}))
    monkeypatch.setattr(md.sys, 'stdin', types.SimpleNamespace(isatty=lambda: False))
    assert md.download_model(md.ModelType.DRIVING, 'old_registry_model') == 1
    assert 'Skipping incompatible model' in capsys.readouterr().out

  def test_registry_path_compatible_model_still_downloads(self, dl_env, monkeypatch, capsys):
    _, cat = dl_env
    cat.UNLOCK_MARKER.write_text('')
    monkeypatch.setattr(md, 'load_registry', lambda: (
      {'new_registry_model': {
        'name': 'New Registry Model', 'commit': 'f' * 40, 'date': '2025-10-20',
        'files': ['driving_vision.onnx', 'driving_policy.onnx'],
      }}, {}))
    calls = []
    monkeypatch.setattr(md, 'download_file', lambda url, dest, desc=None: calls.append(url))
    assert md.download_model(md.ModelType.DRIVING, 'new_registry_model') == 0
    assert len(calls) == 2


def _commit(sha, message, date='2025-12-01T00:00:00Z'):
  return {'sha': sha, 'commit': {'message': message, 'committer': {'date': date}}}


class TestScanUpstreamModels:
  def test_parses_a_standard_model_commit(self):
    out = md.scan_upstream_models([_commit('a' * 40, 'Nice Model (#37727)')])
    assert len(out['candidates']) == 1
    c = out['candidates'][0]
    assert c['id'] == 'nice_model_37727'
    assert c['name'] == 'Nice Model'
    assert c['commit'] == 'a' * 40
    assert c['pr'] == '(#37727)'
    assert c['type'] == 'driving'
    assert c['files'] == ['driving_supercombo.onnx']
    assert c['upstream_reverted'] is None

  def test_detects_dm_models(self):
    out = md.scan_upstream_models([_commit('b' * 40, 'DM: Sharp Eyes (#37800)')])
    c = out['candidates'][0]
    assert c['type'] == 'dm'
    assert c['files'] == ['dmonitoring_model.onnx']
    assert c['name'] == 'Sharp Eyes'

  def test_skips_commits_before_the_firehose_floor(self):
    out = md.scan_upstream_models([_commit('c' * 40, 'Old Model (#100)', '2025-01-01T00:00:00Z')])
    assert out['candidates'] == []

  def test_revert_commit_itself_is_never_a_candidate(self):
    revert = _commit('d' * 40, f"Revert \"Nice Model (#37727)\"\n\nThis reverts commit {'a' * 40}.")
    out = md.scan_upstream_models([revert])
    assert out['candidates'] == []
    assert out['reverted'] == {'a' * 40: 'd' * 40}

  def test_reverted_model_stays_a_candidate_and_is_marked(self):
    """A revert is not a road test — the model must remain drivable and catalogable."""
    revert = _commit('d' * 40, f"Revert \"Nice Model (#37727)\"\n\nThis reverts commit {'a' * 40}.")
    model = _commit('a' * 40, 'Nice Model (#37727)')
    out = md.scan_upstream_models([revert, model])
    ids = [c['id'] for c in out['candidates']]
    assert ids == ['nice_model_37727']
    assert out['candidates'][0]['upstream_reverted'] == 'd' * 40

  def test_pr_fallback_when_message_has_no_pr_number(self, monkeypatch):
    class _Resp:
      def raise_for_status(self): pass
      def json(self): return [{'number': 12345, 'title': 'Fallback Model'}]
    monkeypatch.setattr(md.requests, 'get', lambda *a, **k: _Resp())
    out = md.scan_upstream_models([_commit('e' * 40, 'some model bump')])
    c = out['candidates'][0]
    assert c['pr'] == '#12345'
    assert c['name'] == 'Fallback Model'
    assert c['id'] == 'fallback_model_12345'

  def test_pr_fallback_failure_drops_the_commit(self, monkeypatch):
    def _boom(*a, **k):
      raise RuntimeError('network down')
    monkeypatch.setattr(md.requests, 'get', _boom)
    assert md.scan_upstream_models([_commit('f' * 40, 'unlabelled bump')])['candidates'] == []

  def test_id_matches_the_catalog_format(self):
    """Catalog ids like pop_model_37727 come from this function — they must agree."""
    out = md.scan_upstream_models([_commit('0' * 40, 'POP model (#37727)')])
    assert out['candidates'][0]['id'] == 'pop_model_37727'

  def test_skip_commits_drops_the_candidate_without_a_pr_fallback_call(self, monkeypatch):
    """Finding 3 regression: a commit already in the registry would be
    discarded by update_registry_from_github anyway, so it must never reach
    the unauthenticated, 60/hr-shared-limit PR-fallback lookup. skip_commits
    must short-circuit BEFORE that network call, not just filter results
    after the fact."""
    def _boom(*a, **k):
      raise AssertionError('PR-fallback network call must not happen for a skipped commit')
    monkeypatch.setattr(md.requests, 'get', _boom)

    out = md.scan_upstream_models(
      [_commit('e' * 40, 'unlabelled bump')],  # no '(#' -> would hit PR fallback
      skip_commits={'e' * 40},
    )
    assert out['candidates'] == []

  def test_skip_commits_default_none_preserves_existing_behavior(self, monkeypatch):
    """Default (no skip_commits) must behave exactly as before: the
    PR-fallback call still happens for a commit without a `(#NNNNN)`."""
    calls = []

    class _Resp:
      def raise_for_status(self): pass
      def json(self): return [{'number': 999, 'title': 'Still Called'}]

    def _get(*a, **k):
      calls.append(1)
      return _Resp()

    monkeypatch.setattr(md.requests, 'get', _get)
    out = md.scan_upstream_models([_commit('e' * 40, 'some model bump')])
    assert len(calls) == 1
    assert out['candidates'][0]['name'] == 'Still Called'


class TestUpdateRegistryFromGithub:
  def test_skips_pr_fallback_for_a_commit_already_in_the_registry(self, tmp_path, monkeypatch):
    """Finding 3 wiring: update_registry_from_github must compute
    existing_commits BEFORE calling scan_upstream_models and pass it as
    skip_commits, so a commit already in the registry never reaches the
    PR-fallback network call — it would be discarded on the way out anyway."""
    registry_file = tmp_path / 'model_registry.json'
    registry_file.write_text(json.dumps({
      'driving_models': {'old_model_1': {'commit': 'e' * 40, 'pr': '#1',
                                          'files': [], 'name': 'Old', 'date': '2025-12-01'}},
      'dm_models': {},
    }))
    monkeypatch.setattr(md, 'REGISTRY_FILE', registry_file)

    commits_resp = MagicMock()
    commits_resp.raise_for_status.return_value = None
    # 'e' * 40 has no '(#NNNNN)' -> would hit the PR-fallback call unless
    # skip_commits filters it out first.
    commits_resp.json.return_value = [_commit('e' * 40, 'unlabelled bump')]

    calls = []

    def _get(url, **kwargs):
      calls.append(url)
      if 'commits' in url and 'pulls' not in url:
        return commits_resp
      raise AssertionError(f'unexpected/PR-fallback request: {url}')

    monkeypatch.setattr(md.requests, 'get', _get)
    rc = md.update_registry_from_github()

    assert rc in (0, None)
    # Only the commits-list requests happened (one per model file) — no PR-fallback lookup.
    assert len(calls) == 2


_MODELS = 'openpilot/selfdrive/modeld/models'
_DRIVING_PATH = f'{_MODELS}/driving_supercombo.onnx'
_DM_PATH = f'{_MODELS}/dmonitoring_model.onnx'


class TestUpdateRegistryPerFile:
  """The commits API is asked per model file, and the file decides the type."""

  @pytest.fixture
  def registry_file(self, tmp_path, monkeypatch):
    f = tmp_path / 'model_registry.json'
    f.write_text(json.dumps({'driving_models': {}, 'dm_models': {}}))
    monkeypatch.setattr(md, 'REGISTRY_FILE', f)
    return f

  @staticmethod
  def _github(monkeypatch, by_path):
    """Fake commits API: by_path = {path: [commits] or an exception}. Returns the paths asked."""
    asked = []

    def _get(url, params=None, **kwargs):
      assert url == 'https://api.github.com/repos/commaai/openpilot/commits', url
      asked.append(params['path'])
      answer = by_path[params['path']]
      resp = MagicMock()
      if isinstance(answer, Exception):
        resp.raise_for_status.side_effect = answer
      else:
        resp.json.return_value = answer
      return resp

    monkeypatch.setattr(md.requests, 'get', _get)
    return asked

  def test_queries_each_model_file_not_the_directory(self, registry_file, monkeypatch):
    asked = self._github(monkeypatch, {_DRIVING_PATH: [], _DM_PATH: []})
    assert md.update_registry_from_github() == 0
    assert asked == [_DRIVING_PATH, _DM_PATH]

  def test_type_and_files_come_from_the_file_not_the_message(self, registry_file, monkeypatch):
    # Both messages point the message heuristic at the wrong type.
    self._github(monkeypatch, {
      _DRIVING_PATH: [_commit('a' * 40, 'Cheddar Model (#1)\n\nalso cleans up dmonitoring')],
      _DM_PATH: [_commit('b' * 40, 'Sleep shadow mode (#2)')],
    })
    assert md.update_registry_from_github() == 0
    reg = json.loads(registry_file.read_text())
    assert set(reg['driving_models']) == {'cheddar_model_1'}
    assert reg['driving_models']['cheddar_model_1']['files'] == ['driving_supercombo.onnx']
    assert set(reg['dm_models']) == {'sleep_shadow_mode_2'}
    assert reg['dm_models']['sleep_shadow_mode_2']['files'] == ['dmonitoring_model.onnx']

  def test_commit_touching_both_files_is_added_once_as_driving(self, registry_file, monkeypatch):
    both = _commit('c' * 40, 'DM: two in one (#3)')
    self._github(monkeypatch, {_DRIVING_PATH: [both], _DM_PATH: [both]})
    assert md.update_registry_from_github() == 0
    reg = json.loads(registry_file.read_text())
    assert [m['commit'] for m in reg['driving_models'].values()] == ['c' * 40]
    assert reg['dm_models'] == {}

  def test_revert_of_a_registered_model_is_marked(self, registry_file, monkeypatch):
    registry_file.write_text(json.dumps({'driving_models': {'nice_1': {'commit': 'a' * 40, 'pr': '(#1)'}},
                                         'dm_models': {}}))
    self._github(monkeypatch, {
      _DRIVING_PATH: [_commit('d' * 40, f"Revert \"Nice (#1)\"\n\nThis reverts commit {'a' * 40}.")],
      _DM_PATH: [],
    })
    assert md.update_registry_from_github() == 0
    reg = json.loads(registry_file.read_text())
    assert list(reg['driving_models']) == ['nice_1']
    assert reg['driving_models']['nice_1']['upstream_reverted'] == 'd' * 40

  @pytest.mark.parametrize('broken', [_DRIVING_PATH, _DM_PATH])
  def test_any_failed_request_returns_1_and_leaves_the_registry_alone(self, registry_file, monkeypatch, broken):
    before = registry_file.read_bytes()
    answers = {_DRIVING_PATH: [_commit('a' * 40, 'Nice (#1)')], _DM_PATH: [_commit('b' * 40, 'DM: Eyes (#2)')]}
    answers[broken] = md.requests.HTTPError('403 rate limit')
    self._github(monkeypatch, answers)
    assert md.update_registry_from_github() == 1
    assert registry_file.read_bytes() == before

  def test_upstream_entries_are_never_offered_and_need_the_unlock(self, dl_env, registry_file, monkeypatch, capsys):
    """Connect-on-Device runs update-registry, then check-updates: only the catalog decides what is offered."""
    self._github(monkeypatch, {_DRIVING_PATH: [_commit('a' * 40, 'Brand New Model (#9)')],
                               _DM_PATH: [_commit('b' * 40, 'DM: Brand New Eyes (#10)')]})
    md.check_updates()
    before = json.loads(capsys.readouterr().out.splitlines()[-1])
    assert md.update_registry_from_github() == 0
    reg = json.loads(registry_file.read_text())
    assert 'brand_new_model_9' in reg['driving_models'] and 'brand_new_eyes_10' in reg['dm_models']

    capsys.readouterr()
    md.check_updates()
    assert json.loads(capsys.readouterr().out) == before

    calls = []
    monkeypatch.setattr(md, 'download_file', lambda url, dest, desc=None: calls.append(url))
    assert md.download_model(md.ModelType.DRIVING, 'brand_new_model_9') == 1
    assert md.download_model(md.ModelType.DM, 'brand_new_eyes_10') == 1
    assert calls == []
    assert md.download_model(md.ModelType.DRIVING, 'brand_new_model_9', allow_untested=True) == 0
    assert [u.rsplit('/', 1)[1] for u in calls] == ['driving_supercombo.onnx']


class TestAddModelToRegistry:
  @pytest.mark.parametrize('model_type, key, files', [
    ('driving', 'driving_models', ['driving_supercombo.onnx']),
    ('dm', 'dm_models', ['dmonitoring_model.onnx']),
  ])
  def test_records_the_files_this_version_loads(self, tmp_path, monkeypatch, model_type, key, files):
    f = tmp_path / 'model_registry.json'
    f.write_text(json.dumps({'driving_models': {}, 'dm_models': {}}))
    monkeypatch.setattr(md, 'REGISTRY_FILE', f)
    assert md.add_model_to_registry(model_type, 'x_1', 'X', 'a' * 40, '2026-12-01', 'd', '#1') == 0
    assert json.loads(f.read_text())[key]['x_1']['files'] == files

  def test_file_names_match_the_swapper(self):
    from plugins.model_selector.model_swapper import ModelSwapper, ModelType
    assert md.MODEL_FILES['driving'] == ModelSwapper.MODEL_CONFIGS[ModelType.DRIVING]['onnx_files']
    assert md.MODEL_FILES['dm'] == ModelSwapper.MODEL_CONFIGS[ModelType.DM]['onnx_files']


class TestUpstreamLayout:
  """openpilot nested its tree under openpilot/ (#38219, 2026-06-21) and moved
  Git LFS hosting to Hugging Face (#38841); GitHub and GitLab LFS return 404
  for newer objects (Cheddar, #39255)."""

  def test_lfs_resolution_tries_huggingface_first(self, monkeypatch):
    tried = []
    class Resp:
      def __init__(self, url): self.url = url
      def raise_for_status(self): pass
      def json(self):
        if 'huggingface.co' in self.url:
          return {'objects': [{'actions': {'download': {'href': 'https://cdn.example/obj'}}}]}
        return {'objects': [{'error': {'code': 404, 'message': 'Object does not exist'}}]}
    def post(url, **k):
      tried.append(url); return Resp(url)
    monkeypatch.setattr(md.requests, 'post', post)
    assert md._resolve_lfs_url('f' * 64, 10) == 'https://cdn.example/obj'
    assert tried == ['https://huggingface.co/commaai/openpilot-lfs.git/info/lfs/objects/batch']

  def test_lfs_falls_back_to_older_servers(self, monkeypatch):
    tried = []
    class Resp:
      def __init__(self, url): self.url = url
      def raise_for_status(self): pass
      def json(self):
        if 'github.com' in self.url:
          return {'objects': [{'actions': {'download': {'href': 'https://gh.example/obj'}}}]}
        return {'objects': [{'error': {'code': 404, 'message': 'Object does not exist'}}]}
    def post(url, **k):
      tried.append(url); return Resp(url)
    monkeypatch.setattr(md.requests, 'post', post)
    assert md._resolve_lfs_url('f' * 64, 10) == 'https://gh.example/obj'
    assert 'huggingface.co' in tried[0] and 'github.com' in tried[-1]

  def test_download_uses_the_nested_openpilot_path(self, dl_env, monkeypatch):
    calls = []
    monkeypatch.setattr(md, 'download_file', lambda url, dest, desc=None: calls.append(url))
    assert md.download_model(md.ModelType.DRIVING, 'good_model') == 0
    assert calls == [f"https://raw.githubusercontent.com/commaai/openpilot/{'c' * 40}"
                     "/openpilot/selfdrive/modeld/models/driving_supercombo.onnx"]

  def test_download_falls_back_to_the_pre_nesting_path_on_404(self, dl_env, monkeypatch):
    calls = []
    def fake(url, dest, desc=None):
      calls.append(url)
      if '/openpilot/selfdrive/' in url:
        resp = MagicMock(status_code=404)
        raise md.requests.HTTPError('404 Not Found', response=resp)
    monkeypatch.setattr(md, 'download_file', fake)
    assert md.download_model(md.ModelType.DRIVING, 'good_model') == 0
    assert len(calls) == 2
    assert calls[1].endswith(f"{'c' * 40}/selfdrive/modeld/models/driving_supercombo.onnx")

  def test_non_404_error_does_not_try_the_other_path(self, dl_env, monkeypatch):
    calls = []
    def fake(url, dest, desc=None):
      calls.append(url)
      raise md.requests.HTTPError('500', response=MagicMock(status_code=500))
    monkeypatch.setattr(md, 'download_file', fake)
    assert md.download_model(md.ModelType.DRIVING, 'good_model') == 1
    assert len(calls) == 1
