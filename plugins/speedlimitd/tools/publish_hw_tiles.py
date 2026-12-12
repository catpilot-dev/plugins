#!/usr/bin/env python3
"""Package, describe, gate and prune the published offline_hw tile build.

Used by .github/workflows/osm-hw-tiles.yml. The generator (generate_hw_tiles.py)
writes `offline_hw/<lat2>/<lon2>/<tile>`; this tool turns that tree into one
`<lat2>_<lon2>.tar.gz` archive per 2x2 degree cell plus a manifest.json, refuses
to publish a suspicious build (check_gates), and decides which old dated
releases may be pruned (select_prunable / verify_live).

Subcommands (all print failures on stderr and exit 1 on a failed check):
  package     --tile-dir D --out-dir O --cells-json C
  manifest    --cells-json C --build B --osm-replication R --generator-commit G
              --base-url U --out M
  previous    --release-exists {true,false} --url U --out P
  gate        --manifest M --previous P --tile-dir D [--archive-dir A]
  prunable    --tags-file T --new-tag N --live-manifest M
  verify-live --manifest M --assets-file A --new-build B
  release-state --returncode N --stderr-file F   (gh release view -> exists|absent)
  rerun       --build B --tag-state exists|absent --previous P   (stop|recreate|create)
  replication --headers H                        (extract Last-Modified -> ISO UTC)
  freshness   --last-modified ISO (--live-manifest P | --none) --force true|false   (build|skip)

Pure stdlib except the smoke gates, which parse tiles with pycapnp.
"""
import argparse
import gzip
import hashlib
import json
import os
import re
import sys
import tarfile
import time
import urllib.error
import urllib.request
from collections.abc import Callable

SCHEMA_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'osm_reader.capnp')

MANIFEST_SCHEMA = 1
ARCHIVE_ROOT = 'offline_hw'
TAG_PREFIX = 'osm-hw-'
# Strict dated-release pattern: never matches osm-hw-latest or anything with a suffix.
DATED_TAG_RE = re.compile(r'osm-hw-\d{4}\.\d{2}\.\d{2}', re.ASCII)

COUNT_TOLERANCE = 0.10   # cells and tiles vs the previous build
BYTES_TOLERANCE = 0.25   # total archive bytes vs the previous build
FIRST_BUILD_MIN_CELLS = 100

# Smoke checks: (lat, lon, ref, require motorway, require maxspeed > 0)
SMOKE_G60 = (30.65, 120.72, 'G60')
SMOKE_S20 = (31.2, 121.45, 'S20')

_INT_RE = re.compile(r'-?\d+', re.ASCII)


def cell_of(lat: float, lon: float) -> tuple[int, int]:
  """The 2x2 degree cell (even lat, even lon) containing a point."""
  return (int(lat // 2) * 2, int(lon // 2) * 2)


# ---- packaging ---------------------------------------------------------------

def _sha256_file(path: str) -> str:
  h = hashlib.sha256()
  with open(path, 'rb') as f:
    for chunk in iter(lambda: f.read(1 << 20), b''):
      h.update(chunk)
  return h.hexdigest()


def _list_cells(tile_dir: str):
  """Yield (lat2, lon2, cell_dir) for every <lat2>/<lon2> dir, sorted."""
  for lat_name in sorted(os.listdir(tile_dir), key=lambda s: (not _INT_RE.fullmatch(s), s)):
    lat_path = os.path.join(tile_dir, lat_name)
    if not (_INT_RE.fullmatch(lat_name) and os.path.isdir(lat_path)):
      continue
    for lon_name in sorted(os.listdir(lat_path)):
      lon_path = os.path.join(lat_path, lon_name)
      if _INT_RE.fullmatch(lon_name) and os.path.isdir(lon_path):
        yield int(lat_name), int(lon_name), lon_path


def _write_cell_archive(cell_dir: str, lat: int, lon: int, archive_path: str) -> int:
  """Write a deterministic tar.gz of one cell; return the number of tiles."""
  names = sorted(n for n in os.listdir(cell_dir) if os.path.isfile(os.path.join(cell_dir, n)))
  with open(archive_path, 'wb') as raw:
    with gzip.GzipFile(filename='', mode='wb', fileobj=raw, compresslevel=9, mtime=0) as gz:
      with tarfile.open(fileobj=gz, mode='w', format=tarfile.GNU_FORMAT) as tar:
        for name in names:
          path = os.path.join(cell_dir, name)
          info = tarfile.TarInfo(f'{ARCHIVE_ROOT}/{lat}/{lon}/{name}')
          info.size = os.path.getsize(path)
          info.mtime = 0
          info.mode = 0o644
          info.uid = info.gid = 0
          info.uname = info.gname = ''
          with open(path, 'rb') as f:
            tar.addfile(info, f)
  return len(names)


def package_cells(tile_dir: str, out_dir: str) -> list[dict]:
  """Write one `<lat2>_<lon2>.tar.gz` per cell into out_dir.

  Returns the manifest cell entries {lat, lon, file, sha256, bytes, tiles},
  sorted by (lat, lon). Cells with no tile files are skipped.
  """
  os.makedirs(out_dir, exist_ok=True)
  cells = []
  for lat, lon, cell_dir in _list_cells(tile_dir):
    fname = f'{lat}_{lon}.tar.gz'
    path = os.path.join(out_dir, fname)
    tiles = _write_cell_archive(cell_dir, lat, lon, path)
    if tiles == 0:
      os.remove(path)
      continue
    cells.append({'lat': lat, 'lon': lon, 'file': fname, 'sha256': _sha256_file(path),
                  'bytes': os.path.getsize(path), 'tiles': tiles})
  cells.sort(key=lambda c: (c['lat'], c['lon']))
  return cells


def archive_path_problems(archive_path: str) -> list[str]:
  """Reasons an archive is unsafe: anything but relative regular files under offline_hw/."""
  problems = []
  with tarfile.open(archive_path, 'r:gz') as tar:
    for m in tar.getmembers():
      parts = m.name.split('/')
      if m.name.startswith('/') or '..' in parts or '' in parts[:-1] or os.path.isabs(m.name):
        problems.append(f'{os.path.basename(archive_path)}: unsafe path {m.name!r}')
      elif parts[0] != ARCHIVE_ROOT:
        problems.append(f'{os.path.basename(archive_path)}: {m.name!r} not under {ARCHIVE_ROOT}/')
      elif not m.isreg():
        problems.append(f'{os.path.basename(archive_path)}: {m.name!r} is not a regular file')
  return problems


# ---- manifest ----------------------------------------------------------------

def build_manifest(cells: list[dict], build: str, osm_replication: str,
                   generator_commit: str, base_url: str) -> dict:
  if not base_url.endswith('/'):
    base_url += '/'
  return {
    'schema': MANIFEST_SCHEMA,
    'build': build,
    'osm_replication': osm_replication,
    'generator_commit': generator_commit,
    'base_url': base_url,
    'cells': [dict(c) for c in sorted(cells, key=lambda c: (c['lat'], c['lon']))],
  }


# ---- gates -------------------------------------------------------------------

def _load_schema():
  import capnp
  capnp.remove_import_hook()
  return capnp.load(os.path.abspath(SCHEMA_PATH))


def _cell_ways(tile_dir: str, lat: int, lon: int):
  """Parse every tile of one cell; yields capnp Way readers. Raises on a bad tile."""
  schema = _load_schema()
  cell_dir = os.path.join(tile_dir, str(lat), str(lon))
  if not os.path.isdir(cell_dir):
    return
  for name in sorted(os.listdir(cell_dir)):
    with open(os.path.join(cell_dir, name), 'rb') as f:
      data = f.read()
    tile = schema.Offline.from_bytes_packed(data, traversal_limit_in_words=len(data) * 8)
    yield from tile.ways


def _refs(ref: str) -> set[str]:
  return {r.strip() for r in ref.split(';') if r.strip()}


def _smoke(tile_dir: str, point: tuple, need_motorway: bool, need_speed: bool) -> str | None:
  lat, lon, ref = point
  cell = cell_of(lat, lon)
  label = f'smoke {ref} cell {cell[0]}/{cell[1]} ({lat}, {lon})'
  try:
    for way in _cell_ways(tile_dir, *cell):
      if ref not in _refs(way.ref):
        continue
      if need_motorway and way.highwayType != 'motorway':
        continue
      if need_speed and not way.maxSpeed > 0:
        continue
      return None
  except Exception as e:  # unparseable tile is a gate failure, not a crash
    return f'{label}: cannot parse tiles: {e}'
  need = (' motorway' if need_motorway else '') + (' with maxspeed > 0' if need_speed else '')
  return f'{label}: no ref-{ref}{need} way found'


def _within(new: float, old: float, tol: float) -> bool:
  return abs(new - old) <= tol * old


def check_gates(manifest: dict, previous: dict | None, tile_dir: str,
                archive_dir: str | None = None) -> list[str]:
  """Return the reasons this build must not be published; [] means OK.

  archive_dir (optional) additionally verifies each archive's sha256, size and
  path safety against the manifest.
  """
  fails: list[str] = []
  cells = manifest.get('cells') or []
  n_cells = len(cells)
  n_tiles = sum(c.get('tiles', 0) for c in cells)
  n_bytes = sum(c.get('bytes', 0) for c in cells)

  if manifest.get('schema') != MANIFEST_SCHEMA:
    fails.append(f"manifest schema {manifest.get('schema')!r}, expected {MANIFEST_SCHEMA}")
  if n_cells == 0:
    fails.append('manifest has no cells')

  seen = set()
  for c in cells:
    f = c.get('file', '')
    if (not f or f.startswith('/') or '/' in f or '\\' in f or '..' in f or f.startswith('.')
        or not f.endswith('.tar.gz')):
      fails.append(f'unsafe cell file name {f!r}')
    key = (c.get('lat'), c.get('lon'))
    if key in seen:
      fails.append(f'duplicate cell {key}')
    seen.add(key)

  prev_cells = (previous or {}).get('cells') or []
  if not prev_cells:
    if n_cells < FIRST_BUILD_MIN_CELLS:
      fails.append(f'first build has {n_cells} cells, need at least {FIRST_BUILD_MIN_CELLS}')
  else:
    p_cells = len(prev_cells)
    p_tiles = sum(c.get('tiles', 0) for c in prev_cells)
    p_bytes = sum(c.get('bytes', 0) for c in prev_cells)
    if not _within(n_cells, p_cells, COUNT_TOLERANCE):
      fails.append(f'cell count {n_cells} vs previous {p_cells} is outside +-{COUNT_TOLERANCE:.0%}')
    if p_tiles and not _within(n_tiles, p_tiles, COUNT_TOLERANCE):
      fails.append(f'tile count {n_tiles} vs previous {p_tiles} is outside +-{COUNT_TOLERANCE:.0%}')
    if p_bytes and not _within(n_bytes, p_bytes, BYTES_TOLERANCE):
      fails.append(f'total bytes {n_bytes} vs previous {p_bytes} is outside +-{BYTES_TOLERANCE:.0%}')

  for point, motorway, speed in ((SMOKE_G60, True, False), (SMOKE_S20, False, True)):
    problem = _smoke(tile_dir, point, motorway, speed)
    if problem:
      fails.append(problem)

  if archive_dir is not None:
    for c in cells:
      path = os.path.join(archive_dir, os.path.basename(c.get('file', '')))
      if not os.path.isfile(path):
        fails.append(f"archive {c.get('file')!r} missing from {archive_dir}")
        continue
      if _sha256_file(path) != c.get('sha256'):
        fails.append(f"archive {c.get('file')!r} sha256 does not match the manifest")
      if os.path.getsize(path) != c.get('bytes'):
        fails.append(f"archive {c.get('file')!r} size does not match the manifest")
      try:
        fails.extend(archive_path_problems(path))
      except (tarfile.TarError, OSError, EOFError) as e:
        fails.append(f"archive {c.get('file')!r} unreadable: {e}")
  return fails


# ---- previous manifest / pruning ----------------------------------------------

def load_previous(release_exists: bool, fetch: Callable[[], bytes]) -> dict | None:
  """The live manifest, or None ONLY when no osm-hw-latest release exists yet.

  If the release exists, a failed fetch or an unparseable manifest raises, so
  the job fails instead of silently treating the build as the first one.
  """
  if not release_exists:
    return None
  data = json.loads(fetch())
  if not isinstance(data, dict) or data.get('schema') != MANIFEST_SCHEMA or not isinstance(data.get('cells'), list):
    raise ValueError('previous manifest is not a schema-1 manifest')
  return data


def tag_from_base_url(base_url: str) -> str:
  return base_url.rstrip('/').rsplit('/', 1)[-1]


def select_prunable(tags: list[str], new_build_tag: str, live_manifest_tag: str) -> list[str]:
  """Dated release tags that may be deleted: strict pattern, never new or live."""
  keep = {new_build_tag, live_manifest_tag, TAG_PREFIX + 'latest'}
  return [t for t in tags if DATED_TAG_RE.fullmatch(t) and t not in keep]


def verify_live(manifest: dict, asset_names: set[str], new_build: str) -> list[str]:
  """Reasons the live manifest is not a healthy pointer at the new build; [] = safe to prune."""
  fails = []
  if manifest.get('build') != new_build:
    fails.append(f"live manifest build {manifest.get('build')!r} != new build {new_build!r}")
  base_tag = tag_from_base_url(manifest.get('base_url', ''))
  if base_tag != TAG_PREFIX + new_build:
    fails.append(f"live manifest base_url points at {base_tag!r}, not {TAG_PREFIX + new_build!r}")
  for c in manifest.get('cells', []):
    if c.get('file') not in asset_names:
      fails.append(f"cell asset {c.get('file')!r} missing from the new release")
  return fails


# ---- workflow decisions --------------------------------------------------------

def classify_release_view(returncode: int, stderr: str) -> bool:
  """Interpret `gh release view <tag>`: True = exists, False = absent.

  Only the explicit "release not found" message means absent. Any other
  failure (network, auth, 5xx) raises, so a flaky API can never be mistaken
  for "first build" or "tag free".
  """
  if returncode == 0:
    return True
  if 'release not found' in stderr.lower():
    return False
  raise RuntimeError(f'gh release view failed (rc={returncode}): {stderr.strip()[:300]}')


def rerun_decision(tag_exists: bool, live_manifest: dict | None, new_build: str) -> str:
  """What a (re)run does about the dated release osm-hw-<new_build>.

  stop     the tag exists AND the live manifest already points at it: the build
           is published; change nothing.
  recreate the tag exists but is not live (a partial earlier run): delete it
           and publish again.
  create   no such tag.
  """
  if not tag_exists:
    return 'create'
  live = live_manifest or {}
  if live.get('build') == new_build and tag_from_base_url(live.get('base_url', '')) == TAG_PREFIX + new_build:
    return 'stop'
  return 'recreate'


def replication_from_headers(headers_text: str) -> str:
  """ISO-8601 UTC timestamp from the extract's Last-Modified response header.

  Geofabrik sets Last-Modified to the extract's data timestamp. `curl -L -D`
  (and `curl -sIL`) emit one header block per response, redirects included;
  only the LAST block (the final response) counts, so a Last-Modified on an
  earlier redirect can never be picked up.
  """
  from datetime import timezone
  from email.utils import parsedate_to_datetime
  blocks = [b for b in re.split(r'\r?\n[ \t]*\r?\n', headers_text) if b.strip()]
  value = None
  if blocks:
    for line in blocks[-1].splitlines():
      if line.lower().startswith('last-modified:'):
        value = line.split(':', 1)[1].strip()
  if not value:
    raise ValueError('no Last-Modified header in the final response of the extract download')
  try:
    dt = parsedate_to_datetime(value)
  except (TypeError, ValueError) as e:
    raise ValueError(f'unparseable Last-Modified {value!r}') from e
  return dt.astimezone(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def _parse_iso_utc(value):
  from datetime import datetime, timezone
  try:
    dt = datetime.fromisoformat(str(value).replace('Z', '+00:00'))
  except ValueError:
    return None
  return dt if dt.tzinfo else dt.replace(tzinfo=timezone.utc)


def freshness_decision(extract_last_modified_iso: str, live_manifest: dict | None, force: bool) -> str:
  """'build' or 'skip' for the monthly run.

  build when forced, when there is no live manifest (first build), or when the
  Geofabrik extract is strictly newer than the live build's osm_replication.
  A live osm_replication that is missing or unparseable cannot prove the extract
  is not newer, so it also builds. Anything else is skip.
  """
  if force or not live_manifest:
    return 'build'
  live = _parse_iso_utc(live_manifest.get('osm_replication'))
  extract = _parse_iso_utc(extract_last_modified_iso)
  if live is None or extract is None:
    return 'build'
  return 'build' if extract > live else 'skip'


# ---- CLI ---------------------------------------------------------------------

def _fetch_url(url: str, attempts: int = 3) -> bytes:
  last = None
  for i in range(attempts):
    try:
      with urllib.request.urlopen(url, timeout=60) as r:
        return r.read()
    except (urllib.error.URLError, OSError) as e:
      last = e
      time.sleep(2 * (i + 1))
  raise RuntimeError(f'could not fetch {url}: {last}')


def _read_lines(path: str) -> list[str]:
  with open(path) as f:
    return [ln.strip() for ln in f if ln.strip()]


def _load_json(path: str):
  with open(path) as f:
    return json.load(f)


def _dump_json(obj, path: str):
  with open(path, 'w') as f:
    json.dump(obj, f, indent=1, sort_keys=False)
    f.write('\n')


def _fail(reasons: list[str]) -> int:
  for r in reasons:
    print(f'FAIL: {r}', file=sys.stderr)
  return 1


def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = ap.add_subparsers(dest='cmd', required=True)

  p = sub.add_parser('package')
  p.add_argument('--tile-dir', required=True)
  p.add_argument('--out-dir', required=True)
  p.add_argument('--cells-json', required=True)

  p = sub.add_parser('manifest')
  p.add_argument('--cells-json', required=True)
  p.add_argument('--build', required=True)
  p.add_argument('--osm-replication', required=True)
  p.add_argument('--generator-commit', required=True)
  p.add_argument('--base-url', required=True)
  p.add_argument('--out', required=True)

  p = sub.add_parser('previous')
  p.add_argument('--release-exists', required=True, choices=['true', 'false'])
  p.add_argument('--url', required=True)
  p.add_argument('--out', required=True, help='written as JSON; "null" on the first build')

  p = sub.add_parser('gate')
  p.add_argument('--manifest', required=True)
  p.add_argument('--previous', required=True, help='file written by `previous`')
  p.add_argument('--tile-dir', required=True)
  p.add_argument('--archive-dir')

  p = sub.add_parser('prunable')
  p.add_argument('--tags-file', required=True, help='one release tag per line')
  p.add_argument('--new-tag', required=True)
  p.add_argument('--live-manifest', required=True, help='freshly fetched osm-hw-latest manifest.json')

  p = sub.add_parser('verify-live')
  p.add_argument('--manifest', required=True, help='freshly fetched osm-hw-latest manifest.json')
  p.add_argument('--assets-file', required=True, help='asset names of the new release, one per line')
  p.add_argument('--new-build', required=True)

  p = sub.add_parser('release-state', help='classify `gh release view`: prints exists|absent')
  p.add_argument('--returncode', required=True, type=int)
  p.add_argument('--stderr-file', required=True)

  p = sub.add_parser('rerun', help='prints stop|recreate|create for the dated release')
  p.add_argument('--build', required=True)
  p.add_argument('--tag-state', required=True, choices=['exists', 'absent'], help='state of osm-hw-<build>')
  p.add_argument('--previous', required=True, help='file written by `previous` (live manifest or null)')

  p = sub.add_parser('replication', help='prints the extract timestamp from curl -D headers')
  p.add_argument('--headers', required=True)

  p = sub.add_parser('freshness', help='prints build|skip: is the Geofabrik extract newer than the live build?')
  p.add_argument('--last-modified', required=True, help='extract timestamp, ISO UTC (see `replication`)')
  g = p.add_mutually_exclusive_group(required=True)
  g.add_argument('--live-manifest', help='file written by `previous` (live manifest or null)')
  g.add_argument('--none', action='store_true', help='no live manifest (first build)')
  p.add_argument('--force', required=True, choices=['true', 'false'])

  a = ap.parse_args(argv)

  if a.cmd == 'package':
    cells = package_cells(a.tile_dir, a.out_dir)
    _dump_json(cells, a.cells_json)
    print(f'packaged {len(cells)} cells, {sum(c["tiles"] for c in cells)} tiles, '
          f'{sum(c["bytes"] for c in cells)} bytes', file=sys.stderr)
    return 0
  if a.cmd == 'manifest':
    m = build_manifest(_load_json(a.cells_json), a.build, a.osm_replication, a.generator_commit, a.base_url)
    _dump_json(m, a.out)
    return 0
  if a.cmd == 'previous':
    prev = load_previous(a.release_exists == 'true', lambda: _fetch_url(a.url))
    _dump_json(prev, a.out)
    print('previous: none (first build)' if prev is None else
          f"previous: build {prev.get('build')}, {len(prev['cells'])} cells", file=sys.stderr)
    return 0
  if a.cmd == 'gate':
    fails = check_gates(_load_json(a.manifest), _load_json(a.previous), a.tile_dir, a.archive_dir)
    if fails:
      return _fail(fails)
    print('gates OK', file=sys.stderr)
    return 0
  if a.cmd == 'prunable':
    live = _load_json(a.live_manifest)
    for t in select_prunable(_read_lines(a.tags_file), a.new_tag, tag_from_base_url(live.get('base_url', ''))):
      print(t)
    return 0
  if a.cmd == 'verify-live':
    fails = verify_live(_load_json(a.manifest), set(_read_lines(a.assets_file)), a.new_build)
    if fails:
      return _fail(fails)
    print('live manifest verified', file=sys.stderr)
    return 0
  if a.cmd == 'release-state':
    try:
      with open(a.stderr_file) as f:
        exists = classify_release_view(a.returncode, f.read())
    except RuntimeError as e:
      return _fail([str(e)])
    print('exists' if exists else 'absent')
    return 0
  if a.cmd == 'rerun':
    print(rerun_decision(a.tag_state == 'exists', _load_json(a.previous), a.build))
    return 0
  if a.cmd == 'replication':
    try:
      with open(a.headers) as f:
        print(replication_from_headers(f.read()))
    except ValueError as e:
      return _fail([str(e)])
    return 0
  if a.cmd == 'freshness':
    live = None if a.none else _load_json(a.live_manifest)
    decision = freshness_decision(a.last_modified, live, a.force == 'true')
    if decision == 'skip':
      print(f"Geofabrik extract {a.last_modified} is not newer than live build {live.get('build')} "
            f"({live.get('osm_replication')}); nothing to do. Use force to rebuild.", file=sys.stderr)
    print(decision)
    return 0
  return 2


if __name__ == '__main__':
  sys.exit(main())
