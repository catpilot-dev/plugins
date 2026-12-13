# Connect on Device v0.11.2-2026.12.13

Rolling update for the v0.11.2 channel. Update from the banner at the top of the
COD web page; it applies COD first, then the plugins update if one is waiting,
and COD restarts itself a few seconds later.

## Do this after updating

1. **Reboot the device** after the plugins update (the plugin set changed).
2. **China only: open Map Tiles and download your area.** speedlimitd now reads
   only catpilot's own offline tiles (built monthly for China). Outside China
   there are no OpenStreetMap speed limits any more.

## What's new

- **Map Tiles:** downloads catpilot's own `offline_hw` tiles. "Refresh all
  installed" skips cells that are already current and reports every failure.
  Tile changes are applied safely: an interrupted refresh is finished or undone
  at the next start. The old downloaded tiles are neither read nor touched.
  The tile panel now sits on the speedlimitd card.
- **Mapd binary updates are gone** (the plugin was removed). The old mapd update
  buttons and endpoints no longer exist.
- **Map basemap:** OpenStreetMap tiles replace CARTO, which started returning
  "API key required" tiles. Attribution is shown. AMap stays for China.
- **Onroad guard works on v0.11.2.** COD was still reading `IsOnroad`, which
  v0.11.2 no longer writes, so the guard never fired. It now follows IsOffroad,
  covers screenshots, scans, tile changes, dashboard telemetry and HUD video,
  and stops running renders and clip encodes when the car goes onroad.
- **Data safety and storage:** route metadata saves are atomic and an unreadable
  file is moved aside; storage cleanup runs off the event loop; storage
  thresholds and clip handling reviewed.
- **Updates:** a self-update checks and installs the new release's unmet
  Python requirements before swapping it in.
- **Frontend fixes:** route page playback and HUD loading, route list day
  windows (morning drives east of UTC), units follow IsMetric, startup no longer
  waits for the update check, update failures are shown.

## Notes

- Older COD versions still list the tile download endpoints under /v1/mapd/;
  they now live under /v1/osm/. The frontend and backend ship together, so
  reload the page after updating.
- This release was built from the repository at the release tag.

## Rolling back

If this release is pulled, it is marked as a pre-release; COD then offers the
previous release (v0.11.2) again.
