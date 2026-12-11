# Published OSM Tiles Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Our CI builds `offline_hw` tiles for China every month, and COD downloads and refreshes them from our
release. pfeifer tiles are removed from COD and from speedlimitd.

**Architecture:**
- The plugins repo gets a packaging and manifest tool, plus a CI workflow that builds from Geofabrik, runs the
  sanity gates and publishes dated and rolling releases.
- COD's tile manager switches to our manifest, with sha256 checks and atomic per-cell swaps.
- speedlimitd drops its pfeifer fallback.

**Tech Stack:** Python 3.12, pyosmium, pycapnp, GitHub Actions + `gh`, aiohttp (COD), Svelte (COD frontend).

**Spec:** `docs/superpowers/specs/2026-12-11-osm-hw-tiles-publish-design.md`

## Global Constraints
- **Coverage:** China only, from `https://download.geofabrik.de/asia/china-latest.osm.pbf`. Its md5 must match
  `<url>.md5`.
- **Release names:**
  - dated `osm-hw-YYYY.MM.DD`;
  - rolling `osm-hw-latest`, which holds only `manifest.json` and is uploaded LAST;
  - both are pre-releases, and only the newest dated release is kept (user, 2026-12-11).
- **Cell archives:** `<lat2>_<lon2>.tar.gz`, where lat2 and lon2 are even integers (`floor(x/2)*2`). Entries
  are `offline_hw/<lat2>/<lon2>/<tile>` with relative paths only.
- **Manifest fields:** `schema` (1), `build`, `osm_replication`, `generator_commit`, `base_url`, and `cells[]`
  of `{lat, lon, file, sha256, bytes, tiles}`.
- **COD:**
  - manifest URL `https://github.com/catpilot-dev/plugins/releases/download/osm-hw-latest/manifest.json`,
    cached for 600 s;
  - 2 retries on connection or DNS errors; on HTTP 404, force-refresh the manifest once and retry;
  - writes only under `/data/media/0/osm/`.
- **Deletion and publishing:** nothing is deleted on any device, and no release is published, without the
  user's go.
- **Tests:**
  - plugins: `cd /home/oxygen/catpilot-dev/plugins && PYTHONPATH= uv run pytest -q`
  - COD: the repo's own pytest setup; check `tests/conftest.py` and record the exact command.
- **Commits** are local per repo (plugins `dev`, COD `dev`), with no `Co-Authored-By` lines. Task 3 is
  committed on a local plugins branch `pfeifer-removal` and is merged into `dev` LAST (see Ship order).
- **Unattended publishing (user, 2026-12-11):** once the schedule is enabled, CI publishes and prunes monthly
  without a per-run go, but only if every gate passes.
- **Legacy pfeifer folder (user, 2026-12-11):** leave it. COD gets no "remove old tiles" action, and nothing
  deletes `offline/` automatically.

## Ship order (Director gate 1)
CI checks out plugins `dev`, so anything on `dev` reaches `/dev`-channel devices. The order is:
1. Push plugins `dev` with Tasks 2 and 5 only (tools and workflow). Devices see no behaviour change.
2. Run CI with `dry_run`, then the first real publish (each with a go).
3. Push COD `dev` (Task 4) and deploy it. speedlimitd still falls back to pfeifer tiles, so nothing is lost.
4. Refresh tiles on the device through COD (Task 6).
5. LAST: merge `pfeifer-removal` (Task 3) into plugins `dev` and push. On the release channel, COD and
   plugins are promoted together, with COD first.

## Review Focus
1. **A build with far fewer cells** (an extract-download glitch). CI must refuse to publish.
   Test: `test_gate_rejects_cell_count_drop` (Task 2).
2. **A truncated or tampered archive.** COD must keep the old cell and report an error.
   Test: `test_bad_sha_keeps_old_cell` (Task 4).
3. **Power or app loss mid-refresh.** No half cell: the old dir stays or the new one is complete, and a stale
   `tmp` is cleaned at the next start. Test: `test_swap_is_atomic_and_tmp_cleaned` (Task 4).
4. **The manifest is unreachable** (offline). COD shows the installed cells with "can't check for updates" and
   doesn't crash. Test: `test_manifest_unreachable_lists_installed` (Task 4).
5. **A device with only pfeifer tiles after the update.** speedlimitd reports tiles missing, so the UI warning
   points to COD. Test: `test_pfeifer_only_is_missing` (Task 3).

---

### Task 1: Measure the generator on a full China extract (engineer; no code change unless needed)
- [ ] Run `generate_hw_tiles.py --pbf /home/oxygen/catpilot-dev/osm/china-latest.osm.pbf --out <scratch>`
  (downloaded 2026-12-11) under `/usr/bin/time -v`. Record:
  - peak RSS, wall time, output tile count, output size, and cell count.
- [ ] If peak RSS is above 12 GB, or disk use is above 10 GB, switch the osmium location index to a
  disk-backed index (`--index` option, default unchanged) and measure again.
- [ ] Spot-check the output against the old tiles. For example, the S20 maxspeed count should be ≥ the Aug
  build's.
- [ ] Report the numbers. The PM decides whether the free runner is enough. If it isn't, stop and bring the
  options back to the user.

### Task 2: Packaging, manifest and sanity gates (plugins, engineer)
**Files:**
- Create `plugins/speedlimitd/tools/publish_hw_tiles.py` and `plugins/speedlimitd/tools/tests/test_publish_hw_tiles.py`.
- Add the tests dir to the suite if needed.

**Interfaces:**
- `package_cells(tile_dir: str, out_dir: str) -> list[dict]` writes one archive per cell and returns the cell
  entries with sha256, bytes and tiles.
- `build_manifest(cells, build: str, osm_replication: str, generator_commit: str, base_url: str) -> dict`.
- `check_gates(manifest: dict, previous: dict | None, tile_dir: str) -> list[str]` returns failure reasons; an
  empty list means OK. The gates are:
  - the spec's list: ±10 % cells and tiles, ≥ 100 cells on the first build, the G60 and S20 smoke checks,
    and relative paths only;
  - total bytes within ±25 % of the previous build.
- `load_previous(release_exists: bool, fetch: Callable[[], bytes]) -> dict | None`:
  - None only when the `osm-hw-latest` release does not exist (the first build);
  - if the release exists but the fetch or parse fails, it raises, and the job fails.
- `select_prunable(tags: list[str], new_build_tag: str, live_manifest_tag: str) -> list[str]`:
  - only tags that fully match `^osm-hw-\d{4}\.\d{2}\.\d{2}$`, never `osm-hw-latest`;
  - never the new tag, and never the tag the live manifest's `base_url` points at.
- `verify_live(manifest: dict, asset_names: set[str], new_build: str) -> list[str]`: before pruning, the live
  manifest's build equals the new build and every `cells[].file` exists on the new release.
- A CLI: `publish_hw_tiles.py package|manifest|gate|previous|prunable|verify-live ...` for the workflow.

- [ ] **Step 1: Write the failing tests:**
  - `test_cell_archive_layout`
  - `test_archive_paths_relative_only`
  - `test_manifest_fields`
  - `test_sha256_matches_file`
  - `test_gate_rejects_cell_count_drop`
  - `test_gate_rejects_tile_count_jump`
  - `test_gate_first_build_min_cells`
  - `test_gate_smoke_g60_missing_fails`
  - `test_gate_passes_on_good_build`
  - `test_gate_rejects_total_bytes_jump`
  - `test_previous_fetch_failure_raises_when_release_exists`
  - `test_previous_none_only_when_release_absent`
  - `test_prunable_never_latest_new_or_live`
  - `test_prunable_strict_pattern`
  - `test_verify_live_missing_asset_fails`

  Use tiny synthetic tiles written with the real schema.
- [ ] **Step 2: Implement, run the suite, commit:** `speedlimitd: tile packaging, manifest and publish gates`.

### Task 3: speedlimitd and Driving panel read offline_hw only (plugins, engineer)
**Files:** `plugins/speedlimitd/osm_query.py`, `plugins/ui_mod/driving_panel.py`, their tests, and any
README/DESIGN that mentions pfeifer tiles.
- [ ] Tests:
  - `test_pfeifer_only_is_missing`: only `offline/` has a tile. Expect `tile_missing` True and None.
  - `test_hw_tile_used`.
  - A driving-panel test that only `offline_hw` counts.
- [ ] Remove `TILE_DIR` / `_tile_path` / the pf fallback, keeping the `_hw_tile_path` behaviour. Update the
  2026-08-12 comment block to say pfeifer was removed on 2026-12-11.
- [ ] Commit: `speedlimitd: read offline_hw tiles only (pfeifer removed)`.

### Task 4: COD downloads our manifest and cells (COD repo, engineer)
**Files:** `tile_manager.py`, `handlers/tiles.py`, `tests/test_tile_manager.py`, `tests/test_fix_tiles.py`,
and `frontend/src/lib/pages/TileManager.svelte` + `frontend/src/lib/api.js`.

**Interfaces:**
- `fetch_manifest(force: bool = False) -> dict | None`: cached for 600 s; None when unreachable.
- `get_tiles() -> dict`: `{manifest_build, reachable, cells: [{lat, lon, installed, available_build | None, size_mb}]}`.
  - `installed` is one of: `"none"`; a build string; or `"unknown"`, which means the cell is on disk with no
    `installed.json` record (the C3's hand-made tiles today).
  - On-disk cells the manifest doesn't offer are listed too, so they can be deleted.
- `download_tile(lat, lon)`:
  - uses the manifest entry and downloads with 2 retries;
  - checks the sha256 and path safety, then extracts to `osm/tmp/<lat>_<lon>/`;
  - **Swap:**
    0. call `os.sync()` after extraction, before the first rename;
    1. rename the live `offline_hw/<lat>/<lon>` to the aside dir `offline_hw/<lat>/.<lon>.old` (same
       filesystem, NOT under `tmp`);
    2. rename the new dir to `offline_hw/<lat>/<lon>`;
    3. remove the aside dir;
    4. update `offline_hw/installed.json`, written atomically through a temp file and rename.
- `delete_tile(lat, lon)` removes the cell from `offline_hw` and `installed.json`.
- `recover()` at startup:
  - for each aside dir `.<lon>.old`: if its live dir is missing, rename it back; otherwise delete the aside;
  - then remove the stale `osm/tmp`.
- The pfeifer `TILE_URL` and the `offline/` scan are removed.

- [ ] **Step 1: Write the failing tests:**
  - `test_manifest_cached`
  - `test_manifest_unreachable_lists_installed`
  - `test_download_verifies_sha_and_swaps`
  - `test_bad_sha_keeps_old_cell`
  - `test_unsafe_path_rejected`
  - `test_swap_is_atomic_and_tmp_cleaned`
  - `test_crash_between_renames_restores_old_cell`: live renamed aside, new not yet in place, then `recover()`
    restores the old cell.
  - `test_crash_after_second_rename_drops_aside`
  - `test_on_disk_without_record_is_unknown`
  - `test_retry_on_dns_error`
  - `test_404_refetches_manifest_once`
  - `test_update_available_flag`
  - `test_delete_updates_installed_json`

  Fake the HTTP with a local server or monkeypatched `urlopen`.
- [ ] **Step 2: Implement.** Frontend: the grid shows the cells the manifest offers plus every on-disk cell (when the manifest is unreachable, the
  on-disk cells stay visible), with a badge for
  "installed" or "update available (build date)" and a "Refresh all installed" button, using existing styles.
  Build the frontend with the repo's own build command and record it.
- [ ] **Step 3: Run the COD suite, build the frontend, commit:**
  `tiles: download catpilot's own offline_hw build (pfeifer removed)`.

### Task 5: CI workflow (plugins, engineer; PM runs it)
**Files:** `.github/workflows/osm-hw-tiles.yml`, on `dev`. The PM copies it to the default branch with the
user's go.
- [ ] Triggers: `schedule: cron '0 3 1 * *'` (03:00 UTC on the 1st) and `workflow_dispatch` with a `dry_run`
  input. The checkout is pinned to `dev`, as in model-watch.yml. Permissions: `contents: write`.
- [ ] Steps:
  1. set up Python 3.12 and pip install osmium pycapnp;
  2. download the extract and its md5, then verify;
  3. run the generator with the index chosen in Task 1;
  4. `publish_hw_tiles.py package`, then `manifest`;
  5. `previous`: check whether `osm-hw-latest` exists with `gh release view`. If it exists, the manifest
     fetch must succeed, or the job fails. Then `gate`, failing the job on any reason.
  6. Unless `dry_run`, publish:
     - **If the dated tag already exists (a rerun):** if it is the build the live manifest points at, stop
       with success and change nothing. Otherwise delete that partial dated release and recreate it.
     - Create the dated pre-release with all assets.
     - Upload the manifest to `osm-hw-latest` with clobber, creating that pre-release if missing. Retry the
       upload up to 3 times, because `--clobber` deletes before it uploads; if it still fails, fail the job
       loudly.
  7. Prune:
     - re-fetch the live manifest and list the new release's assets, then run `verify-live`; on any failure,
       skip pruning and fail the job, leaving the new build live;
     - otherwise delete each tag that `prunable` returns.
- [ ] Pin `osmium` and `pycapnp` to the versions Task 1 measured.
- [ ] Verification: the PM triggers a `dry_run` dispatch (with the user's go: it uses CI minutes, no publish),
  then a real one (with the user's go: it publishes).

### Task 6: Device rollout and cleanup (PM; every step needs the user's go)
- [ ] Deploy COD and plugins `dev` to the C3, then reboot.
- [ ] In COD, download or refresh every cell covering the current box. Check that the C3's `offline_hw`
  matches the manifest's sha256 values, and that speedlimitd shows `osmTilesMissing` false on a short check.
- [ ] After ship-order step 5 (the Task 3 merge): redeploy plugins to the C3 and check that `osmTilesMissing`
  stays false and the `osmHwType` matches continue. This is evidence for gate 2.
- [ ] Optional, only with the user's explicit go: delete `/data/media/0/osm/offline` and
  `/data/media/0/osm/offline_hw.bak` on the user's C3. COD itself never deletes them (user).
- [ ] Release-note line from the spec, added to the plugins and COD release notes at promotion time (a
  separate go).

## Risks and cost
- **Free-runner limits** (Task 1 decides). Fallbacks: a disk-backed index, or splitting the build by bbox
  across jobs.
- **CI minutes:** about one long job per month (public repo: free).
- **Release asset churn:** 1 build kept, the size of all of China; measured in Task 1.
- **Fleet users outside China lose OSM tiles.** The user accepted this.
- **No rollback copy once the previous build is pruned** (the user chose to keep one build). A bad build that
  passes every gate stays live until fixed. Recovery means rebuilding by hand from an older extract; the
  2026-07-06 China file is kept locally as `osm/china-2026-07-06.osm.pbf`.
- **The generator keeps every way in a Python list**, which is likely the main RAM cost. If Task 1 forces a
  generator change, add an output-equivalence test: the same input gives byte-identical tiles.
