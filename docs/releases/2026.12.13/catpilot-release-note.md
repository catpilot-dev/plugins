# catpilot v0.11.2 - rolling update 2026.12.13 (optional GitHub release body)

The channel branch `release-v0.11.2` moves forward by nine commits. This is an
exception to the "catpilot frozen between upstream versions" rule: two plugin
features (Pace Lift, C3 SSD engagement fix) need new hook call sites. The update
is applied automatically at the next reboot (openpilot's updater); there is
nothing to click. The first boot after the update rebuilds for a few minutes
before openpilot starts.

**If you use Model Selector:** the update puts the stock driving model file back,
so after the reboot the device runs the stock model. Software shows that the
active model file differs from your selection. Activate your model again in
Software and reboot.

- **Plugin framework:** new hooks `selfdrived.not_running_filter` (a plugin may
  exempt recording-only processes from blocking engagement) and
  `planner.e2e_accel` (a plugin may adjust the experimental-mode acceleration
  request; a non-finite result is discarded).
- **Plugin framework cleanup:** five hook points nothing used are removed
  (`desire.post_update`, `planner.subscriptions`, `torqued.allowed_cars`,
  `ui.connectivity_check`, `ui.hud_speed_color`), and plugind now enforces
  each process's condition (always_run / only_onroad / only_offroad), clears
  stale PID files after a reboot, and runs its update check on its own thread.
  `controls.post_actuators` now runs before the NaN/Inf guard, and the Driving
  panel is no longer overwritten as the default settings panel.
- **First boot and launch:** first-boot setup is marked complete only when both
  the plugins repo and COD are in place (otherwise it retries next boot, with
  bounded network waits). The launcher installs plugins before the c3_compat boot
  patches, and sets the comma three build environment itself.
- **Driving behaviour (upstream ports):** modeld uses a 2.5 m/s floor for the
  low-speed curvature division (openpilot #39182); the gas-override accel boost
  is removed (openpilot #39306).
- **Docs:** DESIGN.md follows the framework cleanup.

Matching plugins release: 2026.12.13 (see its notes). If a device updates
catpilot first, everything keeps working; the new features switch on when the
plugins update arrives, and the plugins update shows a "reboot required" note.
Rolling back: revert this branch first (it applies on its own at the next
reboot), then the plugins.
