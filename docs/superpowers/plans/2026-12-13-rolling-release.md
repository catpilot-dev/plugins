# Rolling release on release-v0.11.2: spec + plan

**User decision (2026-12-13):** "promote both to release-v0.11.2" (SSD health + the BMW MAX fix), and when asked how, chose
**Full rolling release**: merge all of plugins dev, catpilot dev, and a COD rolling release.

## Revision 2 (Director gate 1)

- **How each part updates (Director, verified):**
  - **catpilot:** `updated` is ON by default on community devices (nothing sets DisableUpdates). It swaps catpilot in at
    the next reboot, with no user action.
  - **plugins and COD:** they move only on a user click, either COD apply or the ui_mod panel.
- **Consequence:** **new catpilot + old plugins (c1d4ab4) and old COD** is the normal, unbounded state after the push.
  It is now the primary blocking cell, checked on the C3 first. Known suspect: the release `boot_patch.sh` still fills
  `/data/pip_packages`, which the new launcher drops from PYTHONPATH.
- **The C3 dry run (Task 3) is REQUIRED.** It has pass criteria and a recorded restore procedure.
- **Pace Lift defaulted ON on dev.** The user chose **OFF** for the release; done in dev 1af581e (see Decisions).
- **Rollback order** is defined in R5, and Task 3 proves it.
- **COD publishes BEFORE plugins:** one COD click applies COD and then plugins, so nobody gets the new speedlimitd without
  the tile manager. Before COD publishes, `osm-hw-latest/manifest.json` must be live.
- **The COD tarball is built on cut day,** at the tagged commit (`--rolling` stamps the build date).
- **The release notes say a reboot is required** after updating.

## Decisions

- Pace Lift default for this release: **OFF** (user, 2026-12-13). The engineer task (Task 0) lands on dev before Task 2.
  - **ON (as on dev):** no code change.
  - **OFF:** a dev code change first. Set the `plugin.json` default to `'0'` and change hook.py's `!= '0'` test to an
    explicit `== '1'`. That needs an engineer task with tests, landed on dev before Task 2. A device that already has a
    stored value keeps it.

## Goal

Bring the `release-v0.11.2` channel up to `dev` in all three repos as one rolling release, `2026.12.DD` (DD = cut day).
Devices on the channel get SSD health, the MAX fix, and everything else field-verified on the user's C3 since 0.11.2
shipped (2026-11-09).

## Facts (checked 2026-12-13)

- **catpilot:** `release-v0.11.2` (d82af87dba) is an ancestor of `dev` (df8e4dc21a), so a **fast-forward** of 9 commits is
  possible. Those commits include:
  - two new hook call sites, `selfdrived.not_running_filter` and `planner.e2e_accel`;
  - the removal of five unused hooks;
  - plugin process-condition enforcement;
  - first-boot / launch changes;
  - the modeld low-speed curvature thresholds (#39182 port);
  - the removal of the gas-override accel boost (#39306 port).

  This is an **exception to the release rule** ("catpilot frozen between upstream versions; new hook sites wait for the
  next major"). The user chose it explicitly.
- **plugins:** `dev` is 64 non-merge commits ahead. The release branch's only own commits are the two workflow copies
  (ef8c84f, 4fb45ee), identical to dev's files, so the merge should be trivial.
- **Hooks:** dev plugins need these hooks, which are absent from the catpilot release: `selfdrived.not_running_filter`
  (c3_compat) and `planner.e2e_accel` (pace_lift). `ui.vehicle_settings` (bmw, lane_keeping) shows up in the scan too, but
  is probably called without a literal `hooks.run`; verify. So **plugins cannot go out without catpilot.**
- **COD:** 8 commits since `v0.11.2`: the review passes, the OSM map tiles fix, mapd binary updates dropped, and the new
  tile manager (our own build). Devices self-update COD to the newest `v0.11.2-*` tag.
- **Main user-visible changes:**
  - mapd removed (install.sh migrates devices);
  - speedlimitd reads only our `offline_hw` tiles, **China only** (user accepted the gap for non-China users);
  - Pace Lift;
  - lane_keeping Model Centring;
  - BMW DCC / LKA fixes;
  - c3_compat SSD health;
  - road-info UI;
  - the route map on OSM tiles.
- All of this runs on the user's C3 today, on dev branches of all three repos.

## Scope

- **In:**
  - catpilot `release-v0.11.2` fast-forward to dev;
  - plugins dev merged into `release-v0.11.2`, with `plugin.json` versions bumped to `2026.12.DD` for changed plugins only;
  - `YYYY.MM.DD` tag;
  - COD release `v0.11.2-2026.12.DD` with a tarball;
  - GitHub release notes;
  - an update to `docs/RELEASE_PROCESS.md` recording the catpilot exception.
- **Out:**
  - new features;
  - `main` fast-forward (that is for majors only);
  - installer changes (the stable pointer stays `release-v0.11.2`);
  - the model-eval, sign_vision and arc-toggle branches (not on dev).

## Requirements

- **R1. Ship order:**
  1. COD release `v0.11.2-2026.12.DD`, published after confirming `osm-hw-latest/manifest.json` is live;
  2. plugins `release-v0.11.2` and the tag;
  3. catpilot `release-v0.11.2` (ff).

  All three ship in one session. Whatever the order, the states the user controls must all be safe:
  - (a) **new catpilot + old plugins + old COD:** the default after `updated` and a reboot. BLOCKING; must be verified.
  - (b) new catpilot + new plugins + old COD: tiles come from pfeifer only, so OSM is missing until COD is updated.
  - (c) old catpilot + new plugins: this can last days, because `updated` skips fetches on metered connections for up
    to 3 days. A hook missing from the base must leave the feature inactive, not crash it.
- **R2. OSM continuity:** devices whose only tiles are pfeifer `offline/` lose OSM limits once the new speedlimitd lands,
  until they download `offline_hw` through the new COD. The release notes must say so. The new COD reaches them when the user clicks
  COD's update, which offers the newest `v0.11.2-*`.
- **R3.** Every changed plugin's `plugin.json` version is `2026.12.DD`; unchanged plugins keep theirs.
- **R4. Tests:** the plugins suite passes on the merged release branch; catpilot hook tests pass; COD pytest and vitest
  pass; the COD tarball is built from the tag (`make_release.sh`).
- **R5. Rollback:** record the pre-release heads of all three repos. A rollback is a revert commit pushed to the channel,
  never a force-push; devices only move forward.
  - **Order:** revert catpilot first (it updates by itself), then plugins (on a user click), then mark the bad COD release
    as a prerelease. The shipped COD checker takes the first channel match and offers it when `latest != local`, so the
    previous COD becomes the match again.
  - **Plugins revert after the mapd migration:** Task 3 must prove that a plugins revert re-installs or re-enables mapd
    after install.sh's one-way migration. Otherwise the revert notes must tell users what to do.
- **R6.** Nothing is pushed or published without the user's go after gate 1. Each push gets a final confirm.

## Tasks

1. **Research (engineer, read-only, about 1 h):**
   - How does a community device on `release-v0.11.2` receive catpilot updates? Look at `updated` and the DisableUpdates
     default, check whether first_boot sets it, and work out the C3 path with the c3_compat boot patches, the 3X path and
     the 4 path.
   - What happens when dev plugins run on the release catpilot? Hooks missing from the base, manifest/schema rebuild,
     plugind process conditions (c61a664d9a).
   - Is `ui.vehicle_settings` present in the release?
   - Does install.sh's mapd migration work from the release state?

   - **BLOCKING:** state (a), new catpilot with old plugins (c1d4ab4) and old COD, on the C3, 3X and 4:
     - boot_patch / `/data/pip_packages` against the new launcher's PYTHONPATH;
     - old plugins' hooks that were removed in catpilot dev (cafa6795c5 removed five);
     - old c3_compat boot patches against the new catpilot files;
     - cereal/schema injection.
   - Also check the old ui_mod panel's 120 s `install.sh` timeout against the new install.sh (mapd migration).

   Output: an upgrade-path matrix (device × which part updates when) and a safe-degrade verdict for states (a), (b) and
   (c). If any is unsafe, stop and bring it to the user with a fix proposal; for example, a plugins compat commit shipped
   first.
2. **Release branches, local only (engineer):**
   - catpilot: verify the ff and run the hook tests.
   - plugins: merge dev into `release-v0.11.2`; bump versions for changed plugins only, by diffing each plugin dir
     between the release and dev; run the full suite.
   - COD: run the suites and a trial `make_release.sh` build. The shipped tarball is rebuilt on cut day at the tag.
   - Draft release notes for the plugins and COD GitHub releases. A catpilot release entry is optional; propose one.

   Verification: test output, the list of version bumps with reasons, the tarball md5 against the tree.
3. **Device dry run of the upgrade (PM, with user go):** on the user's C3, simulate a release-channel device being
   updated:
   - Switch catpilot and plugins to the **old** `release-v0.11.2` heads, with the boot patches kept, the c3_compat way.
   - Then point it at the new local release commits: a plugins fetch from a local remote or a pushed temp branch, and the
     catpilot update path from Task 1.
   - Check: boot, plugind applies `.needs_restart`, the mapd migration, OSM tiles found, SSD indicator, onroad engage
     parked.

   Required.
   - **Sequence:** old release heads, then (c) new plugins on old catpilot, then back to the old heads, then (a) new
     catpilot only (the `updated`-style swap plus a reboot), then a COD click, then a plugins click, giving the new release.
   - **Pass criteria at each state:**
     - boots to the onroad-capable UI with no plugind / manager crash loop;
     - parked ignition-on engage works;
     - SSD indicator present (new state);
     - OSM tiles found after the COD refresh;
     - mapd migrated cleanly;
     - `install.sh` finishes within the panel timeout.
   - **Then prove the R5 rollback:** revert the plugins and check mapd and the plugins come back healthy.
   - **Restore:** write the procedure before starting (record the dev heads; ff-only checkout keeping the boot-patched
     files; venv untouched; `.needs_restart` and a reboot; re-seal ro; verify DisableUpdates=1 and branch=dev). Then put
     the C3 back on dev.
4. **Gate 2: Director** reviews the evidence.
5. **Publish (PM, user go):**
   1. check that `osm-hw-latest/manifest.json` is live;
   2. build the COD tarball at the tagged commit on cut day and publish COD release `v0.11.2-2026.12.DD`;
   3. push plugins `release-v0.11.2` and the tag `2026.12.DD`, then create the plugins GitHub release;
   4. push catpilot `release-v0.11.2` (ff).

   Then verify: `install.catpilot.dev/` still serves `release-v0.11.2`; COD on a device sees the new tag; the plugins
   update_checker sees the new head. Also update `docs/RELEASE_PROCESS.md` with the exception.

## Risks

- **Driving-behaviour changes reach 3X/4 users:** the modeld curvature thresholds, the gas-override boost removal and Pace
  Lift. Their field verification is on one C3 / BMW only. Pace Lift default: see Decisions.
- **Non-China users lose OSM speed limits** (mapd and pfeifer are both gone). The user accepted this; it must be stated
  plainly in the notes.
- **Update-path skew** between catpilot and plugins (R1).
- **The catpilot rule exception** sets a precedent; record it in RELEASE_PROCESS.md.
- **Cost:** none (GitHub only).

## Task 1 result (2026-12-13)

No cell is UNSAFE; this comes from static analysis plus install.sh simulations.
- **(a)** is SAFE on C3, 3X and 4.
  - On the C3, the `updated` swap drops the boot patches and the build artifacts. The first boot re-patches and rebuilds
    with scons; the time is unmeasured.
  - There is no automatic fallback if the build fails.
  - The swap was last seen on 0.11.1. Task 3 must time it.
- **(b)** is DEGRADED: no OSM limits until COD is updated and tiles are downloaded.
- **(c)** is DEGRADED: the SSD guard and Pace Lift are inert.
- **Rollback in the R5 order** is SAFE after reboots.
  - A plugins-only revert leaves `pace_lift` active, so the runbook adds `.disabled`.
  - The mapd migration is reversible: old install.sh re-installs mapd. mapd `data/` is lost.
- **Notes:**
  - "reboot required" goes in the release notes: plugind respawns the deleted mapd until a reboot;
  - the cut-day check must confirm there are no new LFS blobs;
  - COD's fetch timeout is 15 s, against a 2.6 MiB fetch.

## Task 3 result (2026-12-13, C3 dry run)

Local channel on the C3: bare repos holding `release-v0.11.2`, moved per stage; old COD v0.11.2 tarball
installed, its releases URL pointed at a local fake API serving the trial tarball. 5 reboots.

| Stage | Result |
|---|---|
| Old heads (catpilot d82af87dba, plugins ef8c84f, COD v0.11.2) | old install.sh 1.2 s |
| (c) new plugins on old catpilot, panel path (fetch + reset + install.sh) | 1.7 s total; mapd migration removed mapd + slots + services; boot clean, plugind/UI stable, no plugin errors |
| R5 plugins revert (revert 2ee7f15 + `-m 1` bf48385 + pace_lift stub with `.disabled`) | 2.9 s; mapd reinstalled `.enforced`, `mapdOut` 20 Hz alive; pace_lift disabled; tree = ef8c84f except pace_lift/ |
| (a) real `updated` fetch (SIGHUP) of df8e4dc21a, reboot | fetch + finalize ~3 min; swap ran on 0.11.2; boot patches re-applied; scons rebuild ~1.5 min (cache hits); old plugins healthy on new catpilot |
| COD click on old COD (fake API) | apply 2.3 s: COD -> 0.11.2-2026.12.13, plugins -> 2ee7f15; new tile manager sees the 27 installed cells as current; reboot clean; Pace Lift fresh default 0; SSD files present; mapd services 0 |
| Restore | dev heads, origins, DisableUpdates=1, POP onnx restored (POP pkl active), PaceLiftEnabled=1, rootfs ro |

Findings:
- **A. Custom driving model reverts to stock after a catpilot update.** The updated swap resets the tree's
  `driving_supercombo.onnx` to the shipped file; in state (a) the stock compiled pkl was active while the tracker
  still said POP. Pre-existing update-path behaviour, but this is the first `updated` catpilot release on the
  0.11.2 channel. Release note: "If you use Model Selector, re-select your model after updating." (A model_selector
  fix is out of scope.)
- **B.** Old install.sh at boot on the new catpilot injected the mapd services twice (duplicate dict keys, same
  values; harmless). The new install.sh removes all of them.
- **C.** Old COD's self-restart hit one `Address already in use`; the service wrapper respawned it within ~6 s.
- **D.** A revert stub's `pace_lift/.disabled` survives a later re-release (install.sh keeps flags). Safe
  direction; note in the runbook.
- **Not done:** parked ignition-on engage per stage (needs the user in the car). The release code equals the dev
  code the user drives daily, except the Pace Lift default and the version strings.

## Gate 2 (Director, 2026-12-13): REVISE, narrow

Release candidates sound, no rework. Before Task 5:
1. State (a) on-car check (catpilot df8e4dc21a + plugins ef8c84f, ignition on, parked): fingerprint, no
   persistent startup alerts, speedlimitd/bus_logger start once, one engage/disengage, zero `hook '…' failed`
   in swaglog, mapd count in services.py stable across two boots; then restore. Or the user waives it.
2. Finding A note lines: DONE (catpilot + plugins notes).
3. Runbook: revert order 2ee7f15 then merge, finding D, stage only `.disabled`, moved into the repo: DONE
   (docs/releases/2026.12.13/, dev 77f054b).
4. Ship the tested COD tarball (md5 5f2f21bd…, tag at 7cc29d4), saved at
   connect-on-device/dist/tested-2026.12.13/. All version strings stay 2026.12.13 whatever the cut day.
If done with rc heads unchanged: APPROVE for Task 5 without resubmitting.

User decisions after gate 2 (2026-12-13): the state (a) on-car check is **waived** (user); finding A (note now,
Model Selector fix later) and the static/offroad-only coverage of (c) and the 3X/4 paths are **accepted**. With
items 2–4 done and the rc heads unchanged, gate 2 counts as APPROVE. Task 5 still needs the user's go.

## Task 5: PUBLISHED 2026-12-13

- osm-hw-latest manifest live (build 2026.12.12, 310 cells).
- COD release v0.11.2-2026.12.13 at 7cc29d4, tested tarball (download md5 5f2f21bd… verified); COD's channel pick lists it first.
- plugins: dev pushed (40f8d56, pre-push suite 1476 passed); release-v0.11.2 ef8c84f -> 2ee7f15; tag 2026.12.13; GitHub release created.
  Shallow fetch ef8c84f -> 2ee7f15 from GitHub: 4.4 s on the dev PC (COD limit 15 s).
- catpilot: release-v0.11.2 d82af87dba -> df8e4dc21a (fast-forward). No catpilot GitHub release (optional, not created).
- Installer stable pointer still release-v0.11.2. RELEASE_PROCESS.md records the exception (dev 40f8d56).
