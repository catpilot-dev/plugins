# Release process

Three repos, two cadences:

| Repo | Cadence | Version scheme |
|------|---------|----------------|
| catpilot | **paced by upstream openpilot** — a release per upstream release, cut when our rebase on that version is done | `vX.Y` or `vX.Y.Z`, as upstream names it |
| plugins | bootstrap at each catpilot release, then **rolling** | bootstrap `vX.Y[.Z]`, rolling `YYYY.MM.DD` |
| connect-on-device (COD) | bootstrap at each catpilot release, then **rolling** | bootstrap `vX.Y[.Z]`, rolling `vX.Y[.Z]-YYYY.MM.DD` |

A **channel** is the version name, for example `v1.0`. Channel names are
compared whole, never by prefix: `v1.0` and `v1.0.1` are different channels.

## How versions reach devices

- **catpilot**: `install.catpilot.dev` serves an installer for a release
  branch (`/` → stable pointer, `/vX.Y[.Z]`). openpilot's own updater
  then follows that branch.
- **First boot**: the release branch carries `payload/`, with the plugins, COD
  and the Python wheels a comma three needs. `payload_install.sh` installs the
  plugins and COD from it without network. It runs on every boot and does
  something only when one of them is missing or on another channel, so moving a
  device to another release through Target Branch works the same way.
- **Without a payload** (`dev`), `first_boot_setup.sh` clones the plugins
  branch with the name of the catpilot branch and downloads a COD release. On a
  `release-*` branch it only fills what the payload did not install, and takes
  only a COD release of its own channel.
- **plugins updates**: plugind's update checker fetches the branch the plugins
  checkout is on and shows that an update is waiting; it installs only when the
  user taps UPDATE. **The release branch is the update channel**: a rolling
  release is a push to it, tagged with the date.
- **COD updates**: always a **pre-built tarball** attached to a GitHub release,
  because COD needs a local build step. COD's self-update picks the highest
  version of its own channel and never crosses to another one.

A new install starts from the plugins and COD in the payload and gets later
rolling releases through these two update checks.

## Branches and tags

- catpilot has two branches: the current `release-vX.Y[.Z]` (the default branch)
  and `dev`. Older release branches go once their users have moved on.
- `dev` — development. In catpilot it starts at the source commit of the current
  release (without the generated commit and its payload) and stays there: most
  development is in plugins. When upstream publishes its next release, `dev` is
  the branch where catpilot's commits are rebased onto it (a forced update). It is
  no install channel: a device would update catpilot without its plugins.
- `release-vX.Y[.Z]` — one channel **branch** per release, in catpilot and
  plugins. In catpilot it holds **generated commits** (below) and changes after
  the release only when it must; in plugins it holds source commits and **moves**,
  carrying rolling releases until the next channel opens. The `release-` prefix
  is needed: a git tag outranks a branch of the same name in ref resolution, so a
  bare `vX.Y` branch would be shadowed by its own tag. Users still type `/v1.0`;
  the installer Worker adds the prefix.
- `main` — plugins and COD only: the source of the current release.
- `vX.Y[.Z]` **tags** — the release point, in all three repos, and what the
  GitHub Releases pages hang off. Upstream has a catpilot tag of the same name on
  another commit, so push ours without creating a local one:
  `git push origin <sha>:refs/tags/v1.0`. The local upstream tag stays for rebase
  work. `git fetch` may then report "would clobber existing tag"; that protects
  the upstream tag and is safe to ignore.
- `YYYY.MM.DD` tags — mark each rolling release on the plugins channel branch.
  Devices follow the branch; these are bookkeeping.

**Never force-push a `release-*` branch.** Devices follow it.

## The generated catpilot commit

A release is one generated commit on top of a catpilot source commit:
`tools/release/build_release.py` (catpilot repo) adds `payload/` from a plugins
commit and a COD tarball. Nothing else changes; LFS files stay pointers and are
downloaded during the install or update. What the payload holds, and what the
builder refuses, is in catpilot's
[DESIGN.md](https://github.com/catpilot-dev/catpilot/blob/release-v1.0/DESIGN.md),
"Release branches".

```bash
tools/release/build_release.py --plugins <plugins repo> --plugins-commit <rev> \
    --cod <cod-vX.Y.tar.gz> --channel vX.Y --out <scratch repo> \
    [--previous <published release commit>]
```

- It pushes nothing. The commit is left on `release-vX.Y` in the `--out` repo,
  with a sha256 report next to it.
- The generated commit is a **leaf**: `main` and `dev` only ever get source
  commits. Never merge it back.
- A release's parent is its source commit: the branch shows openpilot's history,
  catpilot's commits on top, then the release. Every later one on the same
  channel is built with `--previous <published release commit>` and stacks on it
  (its source commit is the second parent), so the branch only moves forward.
- Before a new base, group catpilot's commits by subject (`git diff` against the
  old tip must be empty), so the history shows what catpilot adds to openpilot.

## Cutting a release

**Prepare**

1. Rebase catpilot on the upstream tag. Set `OPENPILOT_VERSION` in
   `openpilot/selfdrive/plugins/manifest.py` to the new version.
2. plugins: set every `plugin.json` `version` to the release (`1.0.0` for `v1.0`)
   and its `min_openpilot` / `max_openpilot` to the new base (`1.0.0` /
   `1.0.99`); a plugin outside that range does not load. `.github/workflows/`
   must be identical to `dev`'s copies.
3. COD: set `VERSION` to `X.Y[.Z]` and build `cod-vX.Y[.Z].tar.gz` with
   `./make_release.sh`.
4. Run the tests of all three repos, then build the generated commit.

**Test the build**

5. Rehearse on a device with nothing published: an update from the previous
   release and a fresh install (catpilot's directories moved aside, nothing
   erased), both with the network off at first boot. Then drive on it. A real
   factory reset is a separate test; if it was not done, the notes say so.
6. **What is published must be the build that was tested.** Record the shas of the
   plugins commit, the COD tarball and the generated commit. Any change after the
   rehearsal means a new build and the tests again.

**Publish**, in this order, reading the live state back after each step

7. COD: GitHub release `vX.Y[.Z]` with the `cod-vX.Y[.Z].tar.gz` asset.
8. plugins: branch `release-vX.Y[.Z]` and tag.
9. catpilot: the generated commit as branch `release-vX.Y[.Z]`, and the tag on
   the same commit. It goes last because devices see the branch at once, and its
   plugins and COD updates must already exist.
10. Install once on a device from `install.catpilot.dev/vX.Y[.Z]`. New users
    still get the previous release at this point.
11. Only if that passes:
    - installer: write `release-vX.Y[.Z]` into `infra/installer/assets/stable`
      and `wrangler deploy` ([installer README](../infra/installer/README.md)).
      Edges serve the old pointer briefly.
    - GitHub default branches: the new channel branch in catpilot and plugins. In
      plugins this matters: `schedule` triggers fire only from the default branch,
      so the upstream watches silently stop otherwise.
    - `main` in plugins to the released commit.
    - the GitHub Releases pages.
12. The previous channel stops receiving rolling updates; its branches stay.

Then restart catpilot's `dev` at the new source commit.

**Going back** to v0.11.2 from v1.0 through Target Branch is not supported:
v0.11.2's launcher does not know the payload and would run the new plugins on the
old tree. For new installs, set the installer pointer back.

## Cutting a rolling release (plugins / COD)

1. Land and field-verify the work on `dev`.
2. Merge (or cherry-pick) onto the current channel branch `release-vX.Y[.Z]`.
3. Set `plugin.json` `version` to `YYYY.MM.DD` — **only for plugins that
   changed**. The version field feeds the schema-rebuild hash and the UI, so
   it should reflect when that plugin last changed.
4. Tag `YYYY.MM.DD`, push branch + tag. Devices on that channel pick it up
   through the normal update flow (offroad, `.needs_restart`).
5. For COD: `./make_release.sh --rolling`, then publish a GitHub release tagged
   `vX.Y[.Z]-YYYY.MM.DD` with the `cod-*.tar.gz` asset. A build from the bootstrap
   form would carry the wrong version.

A rollback is a revert commit pushed to the channel branch. The runbook of the
2026.12.13 release is an example:
[rollback-runbook.md](releases/2026.12.13/rollback-runbook.md).

## What may ride a rolling release

Only changes that work against the **catpilot base** of the current channel:
plugin fixes, tuning, new plugins using existing hooks, COD features. Anything
that needs a new hook call site or another catpilot change waits for the next
release, because plugins can only reach hooks that exist in the installed base.

If catpilot's channel branch must change anyway:

- Change the source, build a new generated commit with `--previous`, and test it
  like a release. A rollback is made the same way, from the reverted source.
- Publish in the same order: COD, plugins, catpilot.
- openpilot's updater applies catpilot at the next reboot without a click, while
  plugins and COD change only on a click. Check every mix of old and new.
- The update resets tracked files, so a Model Selector user's driving model
  returns to the shipped one; the release notes must say so.
