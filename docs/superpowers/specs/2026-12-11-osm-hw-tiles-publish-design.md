# Published OSM tiles: one tile set, built by our CI, refreshed by COD

Date: 2026-12-11. Status: user chose approach A ("go with option A, write the plan").
Added decisions: "we can remove pfeifer offline completely, and COD refreshes from our own build";
coverage is "All of China"; cadence "Monthly"; outside China "China only, accept the gap".

## Intent and why
speedlimitd reads two tile sets:
- `offline_hw`: ours. It holds the road type and the per-lane limits, and speedlimitd prefers it.
- `offline`: pfeifer's. It has no road type and drops `maxspeed:lanes`.

COD's Map Tiles page refreshes only pfeifer's set. Ours is built by hand on a PC and rsynced to the device, so
it goes stale; on the C3 it dates from 2026-08-12. This confused the user, who expected a COD refresh to update
what speedlimitd actually uses.

The aim is one tile set (`offline_hw`), one source (our CI build), and one refresh path (COD).

## Goals
1. **CI build.** A scheduled CI job in the plugins repo, monthly plus manual dispatch:
   - builds `offline_hw` tiles for all of China from the current Geofabrik `asia/china-latest.osm.pbf`;
   - packages them per 2x2° cell;
   - publishes them as GitHub release assets with a manifest.
2. **COD downloads and refreshes from our manifest only**, into `/data/media/0/osm/offline_hw`:
   - it shows each cell's build date, and that an update is available;
   - an update replaces a cell atomically, so speedlimitd never reads a half-written cell.
3. **pfeifer is removed.** COD no longer downloads pfeifer tiles, and speedlimitd no longer reads `offline/`.
4. **The device copy is replaced once.** The hand-made `offline_hw` on the C3 is replaced by the published
   build through COD. Legacy dirs (`offline/`, `offline_hw.bak`) are deleted only with the user's go.

## Non-goals
- Regions outside China. Those users get no OSM tiles, and speedlimitd falls back to vision and lane-count
  inference, as it does at a tile gap today. Adding regions later is a code change, not part of this work.
- Changing how speedlimitd matches roads or uses limits; only the source of its tiles changes.
- Editing OSM data.

## Anti-goals (failure even if it "works")
- **A broken or empty build replaces good tiles on devices.** CI must refuse to publish when sanity checks fail,
  and COD must verify each archive's sha256 before swapping it in.
- **A refresh leaves a cell missing or half-extracted** while speedlimitd runs.
- **Old releases pile up without bound.** Keep only the newest build (user, 2026-12-11).
- **The user's own data is touched outside `osm/`, or anything is deleted without an explicit go.**

## Constraints and facts (verified 2026-12-11)
- **Reachable from the C3:** GitHub release assets download at about 850 KB/s
  (`github.com/.../releases/download/...` redirects to `release-assets.githubusercontent.com`). One attempt
  failed on a transient DNS miss, so downloads retry.
- **Tile format and generator:**
  - `osm_reader.capnp`, 0.25° tiles, layout `offline_hw/<lat2>/<lon2>/<minlat>_<minlon>_<maxlat>_<maxlon>`.
  - The generator is `plugins/speedlimitd/tools/generate_hw_tiles.py` (pyosmium + pycapnp).
  - Its resource use on a full China extract is UNMEASURED, and the runner has 4 vCPU, 16 GB RAM and 14 GB
    disk. Measure it first (plan Task 1).
- **Size:** today the C3 holds 941 tiles (388 MB) for lat 27.5–34.5, lon 113.25–122.5. All of China will be
  larger; Task 1 measures it.
- **GitHub limits:** 1000 assets per release and 2 GB per asset. China has at most ~576 2x2° cells, fewer
  with data.
- **CI:** scheduled workflows fire only from the default branch (`release-v0.11.2`) and check out `dev`, the
  pattern in `.github/workflows/model-watch.yml`. Keep the two copies identical.
- **COD today:** `tile_manager.py` (pfeifer URL, `offline/`), `handlers/tiles.py`, and
  `frontend/src/lib/pages/TileManager.svelte` (a Leaflet grid of 2x2° cells). It has its own onroad guard.
- **speedlimitd today:**
  - `osm_query.py` prefers the `offline_hw` path and falls back to `offline`; `tile_missing` drives the UI
    warning.
  - `ui_mod/driving_panel.py:48` checks both dirs.

## Revision after Director gate 1 (2026-12-11)
- **Ship order:** tools and workflow first, then the first publish, then COD, then the device refresh. The
  speedlimitd pfeifer removal goes LAST.
- **Crash-safe swap:** the aside dir sits in the cell's parent dir, and a startup `recover()` restores it.
- **Prune:** a tested function with a strict tag pattern, which never prunes the live, new or `latest` build.
  Pruning runs only after the live manifest is verified.
- **Previous manifest:** a fetch failure fails the job; the first-build path applies only when no
  `osm-hw-latest` release exists.
- **Installed states:** none, a build, or unknown (on disk with no record).
- **User decisions:** unattended monthly publishing is OK; leave the legacy `offline/` folder (no COD
  removal action).

## Approaches
- **A (chosen): our CI publishes per-cell archives and a manifest; COD downloads them.** The device does no heavy
  work, there is one source, and freshness is visible.
- B: COD builds tiles on the device from the China extract. Rejected: 1.6 GB downloads, osmium on AGNOS 4.9,
  RAM, and fragility.
- C: keep pfeifer outside China. Rejected by the user, who chose China only and accepts the gap.

## Design (decided)
- **Publishing:**
  - Every build creates a dated release `osm-hw-YYYY.MM.DD` with:
    - one asset per 2x2° cell, `<lat2>_<lon2>.tar.gz`, whose entries are `offline_hw/<lat2>/<lon2>/<tile>`
      (relative paths only);
    - `manifest.json`.
  - A rolling release `osm-hw-latest` carries only `manifest.json`, which is copied from the dated release as
    the LAST publish step, so clients never see a manifest that points at missing assets.
  - Only the newest dated release is kept (user). The previous one is deleted after `osm-hw-latest` points at the
    new build. A COD holding a cached old manifest gets a 404, so it re-fetches the manifest once and retries.
  - Releases are marked pre-release, so they never become the repo's "Latest" release, which the app release
    chain uses.
- **Manifest:**

  ```json
  {"schema": 1,
   "build": "2026.12.01",
   "osm_replication": "<Geofabrik extract timestamp>",
   "generator_commit": "<sha>",
   "base_url": "https://github.com/catpilot-dev/plugins/releases/download/osm-hw-2026.12.01/",
   "cells": [{"lat": 30, "lon": 120, "file": "30_120.tar.gz", "sha256": "…", "bytes": 0, "tiles": 0}]}
  ```

- **CI sanity gates; publishing is refused if any of these fails:**
  - the extract md5 matches Geofabrik's `.md5`;
  - the cell count and total tile count are each within ±10 % of the previous published manifest (on the first
    build, ≥ 100 cells);
  - smoke checks: the cell containing (30.65, 120.72) parses with the schema and has a ref-G60 motorway way, and
    the cell containing (31.2, 121.45) has a ref-S20 way with a non-zero maxspeed (the per-lane fold);
  - every archive lists only relative paths under `offline_hw/`.
- **COD:**
  - Fetch the manifest from `releases/download/osm-hw-latest/manifest.json`, cached for 10 min.
  - The grid shows the cells the manifest offers, and marks installed cells and those with a newer build.
  - Download or refresh a cell: download to `osm/tmp`, then verify the sha256 and the archive's path safety,
    then extract to `osm/tmp/<cell>`, then rename the live cell dir aside, rename the new one in, and delete the
    old one. Record the installed cell build in `offline_hw/installed.json`.
  - Retry a download twice on connection or DNS errors. On HTTP 404, force-refresh the manifest once and retry
    (the previous build was pruned).
  - Delete removes the cell from `offline_hw/`.
  - The pfeifer code and URL are removed.
  - The onroad guard is unchanged.
- **speedlimitd:**
  - `osm_query.py` reads only `offline_hw`, and the pfeifer path and constant are removed.
  - `tile_missing` means "no offline_hw tile".
  - `driving_panel.py` checks only `offline_hw`.
- **Ship order:** COD first, or together with the plugins change. Otherwise a device whose only tiles are
  pfeifer's loses OSM before it can fetch ours. Release-note line: "Map tiles now come from catpilot's own
  monthly build (China); refresh them in Connect-on-Device. pfeifer tiles are no longer used."

## Left to the builder
- How to package (Python tarfile or tar) and how to compute sha256.
- How to use the Actions cache for the extract, if it helps.
- The COD UI wording and the badge styling, following the existing TileManager look.
- The osmium node-location index type, chosen from the Task 1 measurements: if RAM runs out, use a disk-backed
  index such as `dense_file_array` or `sparse_file_array`.
