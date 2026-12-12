"""Tests for publish_hw_tiles: packaging, manifest, gates, previous/prune logic.

Tiles are tiny synthetic ones written with the real schema (osm_reader.capnp)
through generate_hw_tiles.write_tiles, so the smoke gates parse real capnp.
"""
import json
import os
import sys
import tarfile

import pytest

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if TOOLS_DIR not in sys.path:
  sys.path.insert(0, TOOLS_DIR)

pytest.importorskip('capnp')

import generate_hw_tiles as gen  # noqa: E402
import publish_hw_tiles as pub  # noqa: E402

G60_POINT = (30.65, 120.72)
S20_POINT = (31.2, 121.45)


def _way(point, ref='', highway='motorway', maxspeed=0.0):
  lat, lon = point
  return {'name': '', 'ref': ref, 'highway': highway, 'maxspeed': maxspeed, 'lanes': 3,
          'oneway': True, 'nodes': [(lat, lon), (lat + 0.01, lon + 0.01)]}


def _write(out_dir, ways):
  tiles = gen.bin_ways_into_tiles(ways)
  assert gen.write_tiles(tiles, str(out_dir)) == len(tiles)
  return tiles


def _good_ways():
  return [_way(G60_POINT, ref='G60'),
          _way(S20_POINT, ref='S20', highway='motorway', maxspeed=100 / 3.6),
          _way((40.1, 116.3), ref='G6', maxspeed=33.0)]  # a second cell


@pytest.fixture
def tile_dir(tmp_path):
  d = tmp_path / 'offline_hw'
  _write(d, _good_ways())
  return str(d)


def _entry(lat, lon, tiles=10, nbytes=1000):
  return {'lat': lat, 'lon': lon, 'file': f'{lat}_{lon}.tar.gz', 'sha256': 'a' * 64,
          'bytes': nbytes, 'tiles': tiles}


def _manifest(n_cells, tiles=10, nbytes=1000, build='2026.12.01'):
  cells = [_entry(2 * i, 100, tiles, nbytes) for i in range(n_cells)]
  return pub.build_manifest(cells, build, 'ts', 'abc123',
                            f'https://example.test/releases/download/osm-hw-{build}/')


# ---- packaging ----------------------------------------------------------------

def test_cell_archive_layout(tile_dir, tmp_path):
  out = tmp_path / 'out'
  cells = pub.package_cells(tile_dir, str(out))
  assert sorted(os.listdir(out)) == ['30_120.tar.gz', '40_116.tar.gz']
  assert [(c['lat'], c['lon'], c['file']) for c in cells] == \
      [(30, 120, '30_120.tar.gz'), (40, 116, '40_116.tar.gz')]
  with tarfile.open(out / '30_120.tar.gz') as tar:
    names = tar.getnames()
  assert names and all(n.startswith('offline_hw/30/120/') for n in names)
  assert all(m.isreg() for m in tarfile.open(out / '30_120.tar.gz').getmembers())
  # tile count in the entry equals the files under the cell dir
  n_files = len(os.listdir(os.path.join(tile_dir, '30', '120')))
  assert cells[0]['tiles'] == n_files == len(names)


def test_archive_paths_relative_only(tile_dir, tmp_path):
  out = tmp_path / 'out'
  pub.package_cells(tile_dir, str(out))
  for f in os.listdir(out):
    assert pub.archive_path_problems(str(out / f)) == []
    with tarfile.open(out / f) as tar:
      for n in tar.getnames():
        assert not n.startswith('/') and '..' not in n.split('/')
  # a hostile archive is flagged
  bad = tmp_path / 'bad.tar.gz'
  with tarfile.open(bad, 'w:gz') as tar:
    info = tarfile.TarInfo('../evil')
    tar.addfile(info)
    info = tarfile.TarInfo('/abs/evil')
    tar.addfile(info)
    info = tarfile.TarInfo('elsewhere/x')
    tar.addfile(info)
  problems = pub.archive_path_problems(str(bad))
  assert len(problems) == 3


def test_manifest_fields(tile_dir, tmp_path):
  cells = pub.package_cells(tile_dir, str(tmp_path / 'out'))
  m = pub.build_manifest(cells, '2026.12.01', '2026-12-10T21:21:00Z', 'deadbeef',
                         'https://github.com/catpilot-dev/plugins/releases/download/osm-hw-2026.12.01/')
  assert set(m) == {'schema', 'build', 'osm_replication', 'generator_commit', 'base_url', 'cells'}
  assert m['schema'] == 1 and m['build'] == '2026.12.01'
  assert m['generator_commit'] == 'deadbeef' and m['osm_replication'] == '2026-12-10T21:21:00Z'
  assert m['base_url'].endswith('/osm-hw-2026.12.01/')
  assert all(set(c) == {'lat', 'lon', 'file', 'sha256', 'bytes', 'tiles'} for c in m['cells'])
  json.dumps(m)  # serialisable


def test_sha256_matches_file(tile_dir, tmp_path):
  import hashlib
  out = tmp_path / 'out'
  for c in pub.package_cells(tile_dir, str(out)):
    data = (out / c['file']).read_bytes()
    assert c['sha256'] == hashlib.sha256(data).hexdigest()
    assert c['bytes'] == len(data)


def test_packaging_is_deterministic(tile_dir, tmp_path):
  a = pub.package_cells(tile_dir, str(tmp_path / 'a'))
  b = pub.package_cells(tile_dir, str(tmp_path / 'b'))
  assert [c['sha256'] for c in a] == [c['sha256'] for c in b]


# ---- gates ---------------------------------------------------------------------

def test_gate_passes_on_good_build(tile_dir, tmp_path):
  out = tmp_path / 'out'
  cells = pub.package_cells(tile_dir, str(out))
  m = pub.build_manifest(cells, '2026.12.01', 'ts', 'c', 'https://x/osm-hw-2026.12.01/')
  prev = pub.build_manifest(cells, '2026.11.01', 'ts', 'c', 'https://x/osm-hw-2026.11.01/')
  assert pub.check_gates(m, prev, tile_dir, archive_dir=str(out)) == []


def test_gate_first_build_min_cells(tile_dir):
  fails = pub.check_gates(_manifest(99), None, tile_dir)
  assert any('first build' in f for f in fails)
  assert not any('first build' in f for f in pub.check_gates(_manifest(100), None, tile_dir))


def test_gate_rejects_cell_count_drop(tile_dir):
  prev = _manifest(100)
  fails = pub.check_gates(_manifest(85), prev, tile_dir)
  assert any('cell count' in f for f in fails)
  assert not any('cell count' in f for f in pub.check_gates(_manifest(95), prev, tile_dir))


def test_gate_rejects_tile_count_jump(tile_dir):
  prev = _manifest(100, tiles=10)
  fails = pub.check_gates(_manifest(100, tiles=13), prev, tile_dir)
  assert any('tile count' in f for f in fails)
  assert not any('tile count' in f for f in pub.check_gates(_manifest(100, tiles=10), prev, tile_dir))


def test_gate_rejects_total_bytes_jump(tile_dir):
  prev = _manifest(100, nbytes=1000)
  assert any('total bytes' in f for f in pub.check_gates(_manifest(100, nbytes=1300), prev, tile_dir))
  assert any('total bytes' in f for f in pub.check_gates(_manifest(100, nbytes=700), prev, tile_dir))
  assert not any('total bytes' in f for f in pub.check_gates(_manifest(100, nbytes=1200), prev, tile_dir))


def test_gate_smoke_g60_missing_fails(tmp_path):
  d = tmp_path / 'offline_hw'
  ways = _good_ways()
  ways[0] = _way(G60_POINT, ref='G92')  # wrong ref
  _write(d, ways)
  fails = pub.check_gates(_manifest(100), None, str(d))
  assert any('G60' in f for f in fails)
  assert not any('S20' in f for f in fails)


def test_gate_smoke_g60_must_be_motorway(tmp_path):
  d = tmp_path / 'offline_hw'
  ways = _good_ways()
  ways[0] = _way(G60_POINT, ref='G60', highway='primary')
  _write(d, ways)
  assert any('G60' in f for f in pub.check_gates(_manifest(100), None, str(d)))


def test_gate_smoke_s20_needs_maxspeed(tmp_path):
  d = tmp_path / 'offline_hw'
  ways = _good_ways()
  ways[1] = _way(S20_POINT, ref='S20', maxspeed=0.0)
  _write(d, ways)
  fails = pub.check_gates(_manifest(100), None, str(d))
  assert any('S20' in f for f in fails)


def test_gate_smoke_corrupt_tile_fails_not_crashes(tile_dir):
  cell = os.path.join(tile_dir, '30', '120')
  for name in os.listdir(cell):
    with open(os.path.join(cell, name), 'wb') as f:
      f.write(b'\xff' * 64)
  fails = pub.check_gates(_manifest(100), None, tile_dir)
  assert any('G60' in f and 'cannot parse' in f for f in fails)


def test_gate_flags_tampered_archive(tile_dir, tmp_path):
  out = tmp_path / 'out'
  cells = pub.package_cells(tile_dir, str(out))
  m = pub.build_manifest(cells, '2026.12.01', 'ts', 'c', 'https://x/osm-hw-2026.12.01/')
  with open(out / cells[0]['file'], 'ab') as f:
    f.write(b'junk')
  fails = pub.check_gates(m, m, tile_dir, archive_dir=str(out))
  assert any('sha256' in f for f in fails)


def test_gate_rejects_unsafe_cell_file(tile_dir):
  m = _manifest(100)
  m['cells'][0]['file'] = '../x.tar.gz'
  assert any('unsafe cell file' in f for f in pub.check_gates(m, None, tile_dir))


# ---- previous manifest ---------------------------------------------------------

def test_previous_none_only_when_release_absent():
  def boom():
    raise AssertionError('must not fetch when the release is absent')
  assert pub.load_previous(False, boom) is None
  m = _manifest(3)
  got = pub.load_previous(True, lambda: json.dumps(m).encode())
  assert got['build'] == m['build']


def test_previous_fetch_failure_raises_when_release_exists():
  def fail():
    raise RuntimeError('network down')
  with pytest.raises(RuntimeError):
    pub.load_previous(True, fail)
  with pytest.raises(ValueError):
    pub.load_previous(True, lambda: b'not json')
  with pytest.raises(ValueError):
    pub.load_previous(True, lambda: b'{"schema": 7, "cells": []}')


# ---- pruning -------------------------------------------------------------------

def test_prunable_never_latest_new_or_live():
  tags = ['osm-hw-latest', 'osm-hw-2026.12.01', 'osm-hw-2026.11.01', 'osm-hw-2026.10.01']
  got = pub.select_prunable(tags, 'osm-hw-2026.12.01', 'osm-hw-2026.11.01')
  assert got == ['osm-hw-2026.10.01']
  assert pub.select_prunable(['osm-hw-latest'], 'osm-hw-2026.12.01', 'osm-hw-2026.12.01') == []


def test_prunable_strict_pattern():
  tags = ['v0.11.2', 'osm-hw-2026.12', 'osm-hw-2026.10.01-rc1', 'osm-hw-2026.10.01\n',
          'xosm-hw-2026.10.01', 'osm-hw-', 'osm-hw-٢٠٢٦.١٠.٠١', 'osm-hw-2026.10.02']
  assert pub.select_prunable(tags, 'osm-hw-2026.12.01', 'osm-hw-2026.12.01') == ['osm-hw-2026.10.02']


def test_tag_from_base_url():
  assert pub.tag_from_base_url('https://h/releases/download/osm-hw-2026.12.01/') == 'osm-hw-2026.12.01'


# ---- verify-live ---------------------------------------------------------------

def test_verify_live_ok():
  m = _manifest(3)
  assert pub.verify_live(m, {c['file'] for c in m['cells']} | {'manifest.json'}, '2026.12.01') == []


def test_verify_live_missing_asset_fails():
  m = _manifest(3)
  assets = {c['file'] for c in m['cells']}
  assets.discard(m['cells'][1]['file'])
  fails = pub.verify_live(m, assets, '2026.12.01')
  assert len(fails) == 1 and 'missing' in fails[0]


def test_verify_live_wrong_build_fails():
  m = _manifest(2, build='2026.11.01')
  assets = {c['file'] for c in m['cells']}
  assert pub.verify_live(m, assets, '2026.12.01')


# ---- CLI -----------------------------------------------------------------------

def test_cli_end_to_end(tile_dir, tmp_path, capsys):
  out, cj, mj, pj = tmp_path / 'out', tmp_path / 'cells.json', tmp_path / 'm.json', tmp_path / 'prev.json'
  assert pub.main(['package', '--tile-dir', tile_dir, '--out-dir', str(out), '--cells-json', str(cj)]) == 0
  assert pub.main(['manifest', '--cells-json', str(cj), '--build', '2026.12.01', '--osm-replication', 'ts',
                   '--generator-commit', 'abc', '--base-url', 'https://x/osm-hw-2026.12.01/',
                   '--out', str(mj)]) == 0
  assert pub.main(['previous', '--release-exists', 'false', '--url', 'unused', '--out', str(pj)]) == 0
  assert json.loads(pj.read_text()) is None
  # first build with 2 cells: the min-cells gate rejects
  assert pub.main(['gate', '--manifest', str(mj), '--previous', str(pj), '--tile-dir', tile_dir,
                   '--archive-dir', str(out)]) == 1
  assert 'first build' in capsys.readouterr().err
  # with itself as previous it passes
  pj.write_text(mj.read_text())
  assert pub.main(['gate', '--manifest', str(mj), '--previous', str(pj), '--tile-dir', tile_dir,
                   '--archive-dir', str(out)]) == 0
  # prunable / verify-live
  tags = tmp_path / 'tags.txt'
  tags.write_text('osm-hw-latest\nosm-hw-2026.12.01\nosm-hw-2026.10.01\n')
  assert pub.main(['prunable', '--tags-file', str(tags), '--new-tag', 'osm-hw-2026.12.01',
                   '--live-manifest', str(mj)]) == 0
  assert capsys.readouterr().out.split() == ['osm-hw-2026.10.01']
  assets = tmp_path / 'assets.txt'
  assets.write_text('manifest.json\n30_120.tar.gz\n')
  assert pub.main(['verify-live', '--manifest', str(mj), '--assets-file', str(assets),
                   '--new-build', '2026.12.01']) == 1
  assets.write_text('manifest.json\n30_120.tar.gz\n40_116.tar.gz\n')
  assert pub.main(['verify-live', '--manifest', str(mj), '--assets-file', str(assets),
                   '--new-build', '2026.12.01']) == 0


# ---- workflow decisions ---------------------------------------------------------

def test_classify_release_view():
  assert pub.classify_release_view(0, '') is True
  assert pub.classify_release_view(1, 'release not found\n') is False
  assert pub.classify_release_view(1, 'Release Not Found') is False


@pytest.mark.parametrize('rc,err', [
  (1, 'HTTP 502: Bad Gateway'),
  (1, 'error connecting to api.github.com'),
  (4, 'gh: To use GitHub CLI in a GitHub Actions workflow, set the GH_TOKEN'),
  (1, ''),
])
def test_classify_release_view_other_errors_raise(rc, err):
  with pytest.raises(RuntimeError):
    pub.classify_release_view(rc, err)


def test_rerun_decision():
  live = _manifest(3, build='2026.12.01')
  # dated tag exists and is the live build: stop, change nothing
  assert pub.rerun_decision(True, live, '2026.12.01') == 'stop'
  # tag exists but the live manifest is an older build: partial, recreate
  assert pub.rerun_decision(True, live, '2026.12.02') == 'recreate'
  assert pub.rerun_decision(True, None, '2026.12.01') == 'recreate'
  # no tag: create
  assert pub.rerun_decision(False, live, '2026.12.02') == 'create'
  assert pub.rerun_decision(False, None, '2026.12.01') == 'create'


def test_rerun_decision_live_build_without_tag_is_not_stop():
  # live manifest names the build but its release tag is gone: rebuild it
  live = _manifest(3, build='2026.12.01')
  assert pub.rerun_decision(False, live, '2026.12.01') == 'create'


def test_rerun_decision_requires_base_url_to_match():
  live = _manifest(3, build='2026.12.01')
  live['base_url'] = 'https://x/releases/download/osm-hw-2026.11.01/'
  assert pub.rerun_decision(True, live, '2026.12.01') == 'recreate'


def test_replication_from_headers():
  hdr = ('HTTP/2 302\r\nlocation: x\r\n\r\n'
         'HTTP/2 200\r\ncontent-length: 5\r\nLast-Modified: Thu, 10 Dec 2026 21:21:45 GMT\r\n\r\n')
  assert pub.replication_from_headers(hdr) == '2026-12-10T21:21:45Z'
  with pytest.raises(ValueError):
    pub.replication_from_headers('HTTP/2 200\r\ncontent-length: 5\r\n\r\n')
  with pytest.raises(ValueError):
    pub.replication_from_headers('HTTP/2 200\r\nLast-Modified: garbage\r\n\r\n')


def test_cli_workflow_decisions(tmp_path, capsys):
  err = tmp_path / 'err.txt'
  err.write_text('release not found\n')
  assert pub.main(['release-state', '--returncode', '1', '--stderr-file', str(err)]) == 0
  assert capsys.readouterr().out.strip() == 'absent'
  assert pub.main(['release-state', '--returncode', '0', '--stderr-file', str(err)]) == 0
  assert capsys.readouterr().out.strip() == 'exists'
  err.write_text('HTTP 502\n')
  assert pub.main(['release-state', '--returncode', '1', '--stderr-file', str(err)]) == 1
  live = tmp_path / 'live.json'
  live.write_text(json.dumps(_manifest(3, build='2026.12.01')))
  assert pub.main(['rerun', '--build', '2026.12.01', '--tag-state', 'exists', '--previous', str(live)]) == 0
  assert capsys.readouterr().out.strip() == 'stop'
  live.write_text('null')
  assert pub.main(['rerun', '--build', '2026.12.01', '--tag-state', 'absent', '--previous', str(live)]) == 0
  assert capsys.readouterr().out.strip() == 'create'
  hdr = tmp_path / 'h.txt'
  hdr.write_text('HTTP/2 200\r\nlast-modified: Thu, 10 Dec 2026 21:21:45 GMT\r\n\r\n')
  assert pub.main(['replication', '--headers', str(hdr)]) == 0
  assert capsys.readouterr().out.strip() == '2026-12-10T21:21:45Z'


# ---- Geofabrik freshness --------------------------------------------------------

def _live(osm_replication='2026-12-10T23:52:11Z', build='2026.12.12'):
  m = _manifest(3, build=build)
  m['osm_replication'] = osm_replication
  return m


def test_freshness_first_build_builds():
  assert pub.freshness_decision('2026-12-12T00:19:26Z', None, False) == 'build'


def test_freshness_newer_builds():
  assert pub.freshness_decision('2026-12-12T00:19:26Z', _live(), False) == 'build'
  # one second newer is enough
  assert pub.freshness_decision('2026-12-10T23:52:12Z', _live(), False) == 'build'


def test_freshness_same_or_older_skips():
  assert pub.freshness_decision('2026-12-10T23:52:11Z', _live(), False) == 'skip'
  assert pub.freshness_decision('2026-12-01T00:00:00Z', _live(), False) == 'skip'


def test_freshness_force_builds():
  assert pub.freshness_decision('2026-12-10T23:52:11Z', _live(), True) == 'build'
  assert pub.freshness_decision('2026-12-01T00:00:00Z', _live(), True) == 'build'


def test_freshness_unusable_live_replication_builds():
  # cannot prove the extract is not newer -> build, never skip
  assert pub.freshness_decision('2026-12-12T00:19:26Z', _live(osm_replication='garbage'), False) == 'build'
  live = _live()
  del live['osm_replication']
  assert pub.freshness_decision('2026-12-12T00:19:26Z', live, False) == 'build'


def test_replication_takes_last_header_block():
  hdr = ('HTTP/2 301\r\nlocation: /asia/china/china-latest.osm.pbf\r\nLast-Modified: Mon, 01 Jan 2024 00:00:00 GMT\r\n\r\n'
         'HTTP/2 307\r\nlocation: /asia/china/china-261211.osm.pbf\r\n\r\n'
         'HTTP/2 200\r\ncontent-length: 5\r\nLast-Modified: Sat, 12 Dec 2026 00:19:26 GMT\r\n\r\n')
  assert pub.replication_from_headers(hdr) == '2026-12-12T00:19:26Z'
  # a Last-Modified on an earlier redirect block must not leak into a final
  # response that has none
  hdr = ('HTTP/2 301\r\nLast-Modified: Sat, 12 Dec 2026 00:19:26 GMT\r\n\r\n'
         'HTTP/2 200\r\ncontent-length: 5\r\n\r\n')
  with pytest.raises(ValueError):
    pub.replication_from_headers(hdr)
  # trailing blank lines after the final block are tolerated; LF-only too
  assert pub.replication_from_headers('HTTP/2 200\nlast-modified: Sat, 12 Dec 2026 00:19:26 GMT\n\n\n') \
      == '2026-12-12T00:19:26Z'


def test_cli_freshness(tmp_path, capsys):
  live = tmp_path / 'live.json'
  live.write_text(json.dumps(_live()))
  base = ['freshness', '--last-modified']
  assert pub.main(base + ['2026-12-12T00:19:26Z', '--live-manifest', str(live), '--force', 'false']) == 0
  assert capsys.readouterr().out.strip() == 'build'
  assert pub.main(base + ['2026-12-10T23:52:11Z', '--live-manifest', str(live), '--force', 'false']) == 0
  cap = capsys.readouterr()
  assert cap.out.strip() == 'skip'
  assert 'not newer than live build 2026.12.12 (2026-12-10T23:52:11Z); nothing to do. Use force to rebuild.' in cap.err
  assert pub.main(base + ['2026-12-10T23:52:11Z', '--live-manifest', str(live), '--force', 'true']) == 0
  assert capsys.readouterr().out.strip() == 'build'
  assert pub.main(base + ['2026-12-10T23:52:11Z', '--none', '--force', 'false']) == 0
  assert capsys.readouterr().out.strip() == 'build'
  # a previous.json holding null means first build
  live.write_text('null')
  assert pub.main(base + ['2026-12-10T23:52:11Z', '--live-manifest', str(live), '--force', 'false']) == 0
  assert capsys.readouterr().out.strip() == 'build'
