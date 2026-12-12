# C3 SSD dropout: warning icon + drive without loggerd (design, 2026-12-11)

## Intent / why
On the C3 the PCIe link to the NVMe SSD (Samsung 980, `/data/media`) sometimes drops ~43 s after a cold
morning boot, right when the onroad processes start. The user suspects marginal C3 board behaviour in the
cold. Failures so far: 11-30, 12-02, 12-08, 12-09 (x2).

When the link drops:
1. ext4 on `/data/media` aborts.
2. loggerd dies.
3. Upstream selfdrived raises `processNotRunning`. That is NO_ENTRY when not engaged, and SOFT_DISABLE when
   engaged ("Process Not Running").

The driver only finds out when engagement is refused. Worse, if the link drops on the highway, openpilot
takes control away for a logging failure.

The user wants two things:
- **(a)** a clear warning while the SSD is gone;
- **(b)** engaging and staying engaged without loggerd.

## Findings that shape the design
- **No recovery without a reboot.** The spike on 2026-12-11, on the parked C3, showed the SSD cannot be
  recovered in userspace on the AGNOS 4.9 kernel. The pci-msm link can be brought back up and the device
  re-enumerates, but the SMMU never releases the device: PCI rescan hangs in `arm_smmu_attach_dev`, and an
  nvme rebind fails with "already attached to other iommu_domain". So the only recovery is a reboot.
- **Prevention is separate work.** APST was disabled on 2026-12-11 (C3 systemd unit `nvme-apst-off.service`);
  this design does not depend on it.
- **The hook already exists.** catpilot already has `selfdrived.events_filter`, which the BMW `lka_mode` uses.
  It runs at the end of `update_events`, and its callback gets `(default, events, CS, CS_prev, enabled)`.
  No catpilot change is needed.

## Goals
1. **Show the problem.**
   - While the SSD is down: a red SSD icon on the onroad view, and a short line saying the SSD is lost and the
     device should be rebooted to recover.
   - While parked: a warning on the offroad home screen.
2. **Don't block driving on logging.** When every process that `managerState` reports as not running is a
   recording/upload-only process, drop `processNotRunning`. Then:
   - engaging is allowed;
   - an engaged drive is not soft-disabled.
3. **Clear on recovery.** The icon disappears once the SSD is back, i.e. after a reboot.

## Non-goals
- Automatic SSD recovery (not possible on this kernel, see the findings).
- Fixing the root cause (APST is already off, under observation; Gen1 speed / L1SS are possible later).
- Changing upstream openpilot code beyond ONE new catpilot hook call site (user 2026-12-11, after Director gate 1:
  filtering at the end of update_events is not exact, see Revision 1).
- Saving logs elsewhere when the SSD is gone.

## Anti-goals (a failure even if it "works")
- Dropping `processNotRunning` when any driving-relevant process is dead (modeld, controlsd, camerad, card,
  plannerd, ...). The filter must be exact.
- The UI or selfdrived blocking on a dead filesystem. Detection must never do I/O on `/data/media`, which can
  hang in D state; it reads sysfs/procfs only.
- An audible or flashing alert that distracts while driving. The icon is silent.

## Revision 1 (2026-12-11, after Director gate 1, user decision): SUPERSEDES earlier sections where they differ
(Behaviour: filter at events_filter; Approach A "no catpilot change"; the hook-chain notes; grey = loggerd only;
the `nvme0/state` rule). The plan (rev 3) is authoritative for interfaces.
- **The end-of-cycle filter is not exact.** While `processNotRunning` is set, selfdrived skips the camera
  checks (`selfdrived.py:361`) and suppresses the `commIssue` / `commIssueAvgFreq` catch-all (`:383-386`).
  Removing the event at `:470` does not restore them, so a stalled modeld or camera would raise nothing.
- **Fix (user chose it):** one new catpilot hook `selfdrived.not_running_filter`. It is called right after
  selfdrived computes `not_running`, and after its upstream `process_not_running` cloudlog (which keeps the
  full set). It runs before `processNotRunning` is added. The plugin removes RECORDING_PROCS from the set.
  When the filtered set is empty, the upstream `else` branch (the camera checks) and the comm catch-all run
  normally. The hook fails safe: on any exception `hooks.run` returns the unfiltered set.
- **`/sys/class/nvme/nvme0/state` does not exist on the C3** (kernel 4.9). Detection is passive only:
  - the ext4 error counter `/sys/fs/ext4/nvme0n1/errors_count` above this process's first reading;
  - `/dev/nvme0n1` mounted `ro` on `/data/media` (down even without `seen`);
  - `/sys/block/nvme0n1` or the `/data/media` mount gone after it was seen (block dev + rw mount).
  No PCI config reads: a live config cycle on the marginal link is unverified when the link is down and would
  confound the APST observation (Director round 2). The failed-state signature (journal abort, then errors_count
  and the ro remount) is kernel-code reasoning; the first real dropout's `c3_ssd_state` reason is the evidence.
- **The hook result is validated at the call site:** a frozenset goes in; the result must be a set that is a
  subset of the input, else the full set is used. A buggy callback can never hide a driving process.
- **The grey icon covers any RECORDING_PROC down**, not only loggerd: a suppression is never invisible.

## Approach (user picked A, 2026-12-11; amended by Revision 1)
- **A. c3_compat plugin only (chosen).**
  - `selfdrived.events_filter` callback for goal 2.
  - Shared SSD-state detection for goals 1 and 3.
  - `ui.render_overlay` for the icon.
  - `ui.home_extend` (or the existing offroad equivalent) for the parked warning.
- **B. Change the manager / process config so loggerd is not required.** Rejected: it edits upstream code
  (catpilot's no-overlay rule) and isn't needed, given the hook.

## Scope of the relaxed check (user, 2026-12-11)
- **Always on for every C3, no toggle.** c3_compat ships to every `tici` install on the release channel, so
  every C3 gets both the relaxed liveness check and the icon.
- **Release notes** must say: "C3: a logging failure (loggerd / SSD) no longer blocks or ends engagement; an
  icon shows instead."

## Behaviour
- **SSD state**, computed from sysfs/procfs only: see Revision 1 for the signals (this replaces the
  `nvme0/state` rule).
  - The C3 only (`device_filter: tici` is already set), and only on devices that have an NVMe at all. If boot
    shows no nvme0 and `/data/media` was never an nvme mount, the feature stays inactive (no false alarm on a
    device without an SSD).
- **Filter**:
  - Get `managerState` in the selfdrived process through the plugin's own non-blocking SubMaster.
  - Compute `not_running` the same way selfdrived does.
  - If `processNotRunning` is in the event set and `not_running` is a non-empty subset of
    RECORDING_PROCS = {loggerd, encoderd, deleter, uploader}, remove `processNotRunning`.
  - Otherwise leave it.
  - This applies whatever the SSD state: a loggerd crash for any other reason is also allowed (user: "allow
    engaged and driving without loggerd").
  - **Evidence for the list:** all 5 logged failures (swaglog `process_not_running`: 11-30, 12-02, 12-08,
    12-09 x2) had `not_running = {'loggerd'}` only.
  - **The list is closed:** the builder must not add processes without the user's approval.
  - **Other blockers:** whether the same failure raises other events (for example `outOfSpace`, from
    hardwared's statvfs on `/data/media/0/realdata`, or `commIssue` if hardwared stalls) is unknown, since no
    rlog exists for those boots. statvfs on an ext4 with an aborted journal normally answers from the
    in-memory superblock.
    - The builder confirms this by code reading and reports it.
    - The filter stays exact: other events are not filtered.
    - If a real event shows another blocker, that is a follow-up for the user.
  - If `managerState` is stale (no update for > 2 s), don't filter (fail-safe: keep the upstream behaviour).
- **Icon (onroad)**:
  - SSD `down`: a red SSD icon plus "SSD lost - reboot to recover".
  - SSD `ok` but loggerd not running: a grey icon plus "Not recording".
  - Otherwise nothing.
  - Placement must not cover existing HUD elements (speed limit sign, set speed, alerts). The builder picks a
    free corner from the current layout.
- **Offroad home**: only the red SSD `down` state, as a warning line or banner. loggerd is not supposed to run
  offroad, so "Not recording" is meaningless there.
- **Grey state, onroad only** (PM call): it shows only when loggerd `shouldBeRunning` and is not running, both
  from `managerState`. The UI adds `managerState` through `ui.state_subscriptions` if it is not already
  subscribed.
- **Logging**: one cloudlog event per state change, e.g. `c3_ssd_state` with the reason. The current
  `/data/log` swaglog is on `/data`, not on the SSD, so it survives.

## Constraints
- **Repo and branch**: the plugins repo, branch `dev`; c3_compat plugin. Tests follow the plugin's existing
  tests/ pattern (`PYTHONPATH= uv run pytest`).
- **UI imports**: all UI imports must be lazy, with class definitions inside the hook function body (the
  catpilot rule).
- **Hook chain**: the `selfdrived.events_filter` hook runs per frame (100 Hz). It must be cheap: sysfs reads
  cached for 1 s, no file I/O on the SSD. The BMW `lka_mode` filter is on the same hook; order should not
  matter (they touch different events).
- **Shared state**: selfdrived and the UI are separate processes. Each computes the SSD state itself from
  sysfs (cheap), so no IPC is needed.
- **Pre-deploy check**: speedlimitd reads OSM data from `/data/media/0/osm`. During the failures the kernel
  logged an ext4 read error from `plugin_speedlim`. This design does not change that, but the builder should
  confirm speedlimitd degrades without crashing (offline test or code read) and report it.
- **Safety**: the driving controls are unchanged. Only the logging-process liveness requirement is relaxed.

## Left to the builder
- Icon artwork (simple vector drawing in raylib is fine), exact position and size.
- Wording of the offroad warning.
- Where the shared SSD-state helper lives inside c3_compat.

## Verification
- **Unit tests**:
  - the SSD-state function against fake sysfs/proc trees: live, missing, dead, ro mount, no NVMe device;
  - the filter: only recording procs down means filtered; any other proc down means kept; stale
    managerState means kept;
  - the overlay draw path called with each state (smoke test, headless where the existing UI tests allow).
- **On device, parked, after deploy**:
  - kill loggerd by hand: expect engagement to stay possible (no `processNotRunning` NO_ENTRY in
    selfdriveState) and the grey icon to show; a reboot clears it;
  - SSD `down` cannot be simulated safely (the spike showed link tests crash or need a reboot). Instead,
    verify the red state by pointing the detector at a fake sysfs path (test hook), then wait for a real cold
    start event.
