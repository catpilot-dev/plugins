# Rolling release 2026.12.13: rollback runbook

Rule: a rollback is a revert commit pushed to the channel branch, never a
force-push. Devices only move forward.

## Pre-release heads (restore targets)

| Repo | Branch / tag | Head |
|---|---|---|
| catpilot | origin/release-v0.11.2 | d82af87dbad8f601c076a519d8463aff31d7036c |
| plugins | origin/release-v0.11.2 | ef8c84f71d7e65603f5617a02f6aeebee3a4f157 (c1d4ab4 + two workflow-only commits) |
| COD | release v0.11.2, tag v0.11.2 | 472665afda12abaef7a7eff901cb942af11016df |

Release candidates (local, not pushed): catpilot rc/release-v0.11.2 = df8e4dc21a
(fast-forward); plugins rc/release-v0.11.2 = 2ee7f15 (merge bf48385 + version bumps).

## Order: catpilot, then plugins, then COD

1. **catpilot (applies by itself).**
   `git checkout release-v0.11.2 && git revert --no-edit d82af87dba..df8e4dc21a`
   (9 commits, newest first), run the hook tests, push. Devices fetch it through
   `updated` (every 1.5 h; up to 3 days on a metered link) and swap it in at the
   next reboot; the first boot after the swap rebuilds with scons.
   Effect: the two new hook call sites disappear, so Pace Lift and the SSD
   engagement guard become inert even if the new plugins are still installed.
   This is the state "old catpilot + new plugins", which is safe (degraded only).
2. **plugins (applies on a user click).** Only needed if the plugin changes
   themselves must go.
   On release-v0.11.2: `git revert --no-edit 2ee7f15` (the version bumps) first,
   then `git revert --no-edit -m 1 bf48385` (the merge), then the pace_lift stub
   below, then push. This order was proven on the C3 (Task 3); reverting the merge
   alone would conflict on the bumped plugin.json files. Devices get it from the Plugins panel Update button or the
   COD banner.
   - mapd comes back: the old install.sh copies the plugin directory, enforces it
     and re-injects cereal slots 17-19 and the mapd services (verified in a
     scratch install run). Its `data/` settings are lost (defaults return). The
     mapd binary and the old tiles were never removed, so the old speedlimitd
     reads them again.
   - A reboot is required after the click (cereal rebuild).
3. **COD.** Mark the bad release as a pre-release (hidden from the checker):
   `gh release edit v0.11.2-2026.12.13 --prerelease --repo catpilot-dev/connect-on-device`
   COD's checker takes the first non-draft, non-prerelease release on the channel
   (v0.11.2 again) and offers it whenever `latest != local`, so devices already on
   the bad build are offered v0.11.2 as an "update"; devices not yet updated see
   nothing. Results are cached on the device for 10 minutes.

## pace_lift stays behind: the stub

`install.sh` never deletes a runtime plugin directory that disappeared from the
repo. After a plugins revert, `/data/plugins-runtime/pace_lift/` stays, enabled.
If catpilot is still the new one, **Pace Lift keeps running** (default OFF, so
only on devices where someone turned it on). Do not rely on step 2 alone.

Mechanism (recommended): the plugins revert commit keeps a stub
`plugins/pace_lift/` (the plugin as shipped plus a committed empty file
`.disabled`). Restore the directory with `git checkout 2ee7f15 -- plugins/pace_lift`,
then stage only the flag: `touch plugins/pace_lift/.disabled && git add -f
plugins/pace_lift/.disabled` (it is gitignored). Never `git add -f` the whole
directory: that commits `__pycache__/*.pyc`. The old
install.sh copies the whole directory including the dotfile (verified in a scratch
run), so the plugin lands disabled; the registry honours `.disabled`. Users can
still re-enable it from the Plugins panel.
Alternative with no dotfile: set `"max_openpilot": "0.11.1"` in the stub's
plugin.json, which makes discover() skip the plugin as incompatible.
Manual fix on one device: `touch /data/plugins-runtime/pace_lift/.disabled`
(or the toggle on COD's plugins page).

## Other leftovers after a plugins revert

- `.overlay_manifest`, per-plugin `data/` of surviving plugins, and any
  `offline_hw` tiles stay; all harmless.
- Cereal files in the tree differ from a never-updated device only in comments
  and service order.
- Until the reboot, plugind's in-memory plugin list still holds the old set
  (it discovers plugins only at start).

## What not to do

- Do not force-push or delete release-v0.11.2 or its tags; devices cannot go
  backwards and the installer pointer stays `release-v0.11.2`.
- Do not revert plugins and leave catpilot on the new tree unless the
  pace_lift stub is in the revert.

## Re-releasing after a rollback

install.sh keeps `.disabled` flags, so the stub's `pace_lift/.disabled` survives a
later re-release (seen on the C3 in Task 3). Pace Lift then stays off; the
re-release notes must tell users to turn it on again under Plugins if they used it.

## Untested

The COD downgrade (marking the bad COD release as a pre-release so devices are
offered v0.11.2 again) was not exercised in the dry run.
