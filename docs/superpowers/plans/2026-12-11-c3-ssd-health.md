# C3 SSD Health Implementation Plan (rev 3, after Director gate 1 round 2)

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:**
- While the NVMe SSD is lost, the C3 shows a red SSD icon (onroad) or banner (offroad).
- While any recording process is down, it shows a grey "Not recording" icon.
- A recording-only process failure no longer blocks or ends engagement. All of selfdrived's other checks stay
  intact.

**Architecture:**
- **catpilot** gets one hook call site, `selfdrived.not_running_filter`. It sits in `update_events` after
  `not_running` is computed and logged, and before `processNotRunning` is added, so the camera and comm checks
  behave exactly as upstream when the filtered set is empty.
- **c3_compat** gets:
  - `ssd_health.py`: SSD state from sysfs/procfs;
  - `recording_filter.py`: the hook callback;
  - `ssd_overlay.py`: the UI;
  - health-check reporting in `compat.py`.

**Tech Stack:** Python 3.12, pytest, pyray, cereal messaging.

**Spec:** `docs/superpowers/specs/2026-12-11-c3-ssd-health-design.md` (user approved; Revision 1 = user
decision after Director gate 1)

## Global Constraints
- **catpilot:**
  - Exactly one new hook call site. Base it on `origin/dev` @ dfdae314a5, which is what the C3 runs. Local
    `dev` is 3 commits behind it; do not base on it.
  - Work in a new worktree `/home/oxygen/catpilot-dev/catpilot-ssd-hook`, branch `ssd-hook`.
- **plugins:** branch `dev`, plugin `plugins/c3_compat` (`device_filter: ["tici"]`).
- **Always on for every C3, no toggle** (user).
- `RECORDING_PROCS = frozenset({"loggerd", "encoderd", "deleter", "uploader"})`. Closed: nothing is added
  without the user's approval.
- **Fail-safe:**
  - Any exception in the hook chain returns the unfiltered `not_running`. This is the `hooks.run` default.
  - The c3 callback also catches internally and returns its input.
- **Detection:** passive only.
  - Never touches files on `/data/media`; no PCI config reads.
  - Reads only:
    - `/sys/fs/ext4/nvme0n1/errors_count`;
    - the existence of `/sys/block/nvme0n1`;
    - `/proc/mounts`.
  - Cached for 1.0 s.
  - Healthy values on the C3 (2026-12-11): `errors_count` 0; the mount line is
    `/dev/nvme0n1 /data/media ext4 rw,...`.
- **UI imports** are lazy, inside functions only.
- **Copy:**
  - red state: "SSD lost - reboot to recover";
  - grey state: "Not recording";
  - cloudlog events `c3_ssd_state` and `c3_recording_filter`.
- **Silent:** no sound, no flashing.
- **Tests:**
  - plugins: `cd /home/oxygen/catpilot-dev/plugins && PYTHONPATH= uv run pytest plugins/c3_compat/tests -q`
  - catpilot hook test: `cd /home/oxygen/catpilot-dev/catpilot-ssd-hook/openpilot && python -m pytest selfdrive/selfdrived/tests/test_not_running_filter_hook.py -q`
    (use the catpilot venv the existing `test_events_filter_hook.py` runs with; record the exact command in the
    report).
- **Commits stay local.** Push, deploy and release-channel promotion each need the user's go. This plan ends at
  `dev`; release-v0.11.2 is a separate decision.

## Review Focus
1. **The hook chain raises** (c3 or any other plugin). Expect the unfiltered set, so `processNotRunning` is
   raised as upstream. Test: `test_hook_exception_keeps_upstream_behaviour` (Task 0).
2. **A driving process is down together with loggerd.** Expect `processNotRunning`, with the camera checks
   skipped as upstream. Tests: `test_mixed_set_keeps_event` (Task 0) and `test_filter_keeps_driving_procs`
   (Task 2).
3. **The filtered set is empty but cameras are stale.** Expect `cameraMalfunction` (the camera check runs
   again). Test: `test_filtered_empty_runs_camera_checks` (Task 0).
4. **The ext4 error counter was already > 0 at process start** (an old error not cleared). Expect no false
   red: the baseline is the first reading. Test: `test_preexisting_errors_not_down` (Task 1).
5. **A C3 with no NVMe.** Expect `absent`, no icon, no banner, and a filter that still works. Tests:
   `test_no_nvme_is_absent` (Task 1) and `test_indicator_absent_is_none` (Task 3).

---

### Task 0: catpilot hook `selfdrived.not_running_filter`

**Files:**
- Modify: `openpilot/selfdrive/selfdrived/selfdrived.py:353-360`
- Create: `openpilot/selfdrive/selfdrived/tests/test_not_running_filter_hook.py` (pattern:
  `test_events_filter_hook.py`)
- Modify: `DESIGN.md` (hook table row, plus the commit table row next to `selfdrived: events_filter`) and
  `RELEASES.md` (one line)

**Interfaces:**
- Produces: `hooks.run('selfdrived.not_running_filter', frozenset(not_running))`, where the callback signature
  is `(current: frozenset[str]) -> frozenset[str]`. The call site accepts the result only if it is a
  `set`/`frozenset` and a subset of the original; anything else (None, wrong type, superset) means the original
  set. The result is used only for the `processNotRunning` decision. The upstream `process_not_running` cloudlog
  and `self.not_running_prev` keep the full set.

- [ ] **Step 1: Write the failing tests.** Drive `update_events` the way `test_events_filter_hook.py` does.
  - `test_hook_filters_before_event`: register a callback that removes `loggerd`; managerState has loggerd
    not running. Expect no `processNotRunning`.
  - `test_mixed_set_keeps_event`: the callback removes `loggerd` and `modeld` is also down. Expect
    `processNotRunning`.
  - `test_filtered_empty_runs_camera_checks`: loggerd removed, camera packets not alive. Expect
    `cameraMalfunction`.
  - `test_hook_exception_keeps_upstream_behaviour`: the callback raises. Expect `processNotRunning`.
  - `test_no_callback_is_upstream`: nothing registered, loggerd down. Expect `processNotRunning`.
  - `test_none_return_keeps_event`: the callback returns None, loggerd down. Expect `processNotRunning`.
  - `test_superset_return_ignored`: the callback adds `"modeld"`. Expect the result rejected and the original set
    used.
  - `test_callback_cannot_mutate_prev`: the callback receives a frozenset; after the cycle
    `self.not_running_prev` equals the full set.
- [ ] **Step 2: Run them.** Expect FAIL.
- [ ] **Step 3: Implement.** After the cloudlog block, compute
  `engage_blocking = hooks.run('selfdrived.not_running_filter', frozenset(not_running))`, then validate it:
  keep it only if it is a `set`/`frozenset` and a subset of `not_running`, otherwise use `not_running`. Use
  `engage_blocking` in place of `not_running` in the `if self.sm.recv_frame['managerState'] and ...:` that adds
  `processNotRunning`. `not_running`, `self.not_running_prev` and the cloudlog stay untouched. `hooks` is already
  imported at `selfdrived.py:25`. Keep the diff to those lines.
- [ ] **Step 4: Run the new test, `test_events_filter_hook.py` and the selfdrived tests.** Expect PASS.
- [ ] **Step 5: Docs rows.** Commit `selfdrived: not_running_filter hook`.

### Task 1: SSD state detection

**Files:**
- Create: `plugins/c3_compat/ssd_health.py`
- Test: `plugins/c3_compat/tests/test_ssd_health.py`

**Interfaces:**
- Produces:
  - `SSD_OK = "ok"`, `SSD_DOWN = "down"`, `SSD_ABSENT = "absent"`
  - `FORCE_DOWN_FLAG = "/tmp/c3_ssd_force_down"`: if it exists, the state is `down` with reason `forced`. It
    is for on-device testing, and a reboot clears it. It is used by the UI and plugind only.
  - `class SsdMonitor`:
    - `__init__(self, root: str = "/", ttl: float = 1.0, clock=time.monotonic)`
    - `state(self) -> tuple[str, str]`: returns `(state, reason)`, cached for `ttl`.
    - `seen` = `/sys/block/nvme0n1` present AND an `rw` `/dev/nvme0n1` mount on `/data/media` (latched).
      `errors_count` from its first successful read is the baseline.
    - Rules, in order:
      1. the force flag means `down` (`"forced"`);
      2. `/dev/nvme0n1` mounted `ro` on `/data/media` means `down` (`"mounted ro"`), no `seen` needed, so a UI
         restart after a dropout still shows red;
      3. `seen` and `/sys/block/nvme0n1` missing means `down` (`"nvme0n1 missing"`);
      4. `errors_count` > baseline means `down` (`"ext4 errors"`);
      5. `seen` and the `/data/media` mount missing means `down` (`"not mounted"`);
      6. never seen means `absent`;
      7. otherwise `ok`.
    - No PCI config reads (Director round 2: a live config cycle on the marginal link, unverified when down,
      confounds the APST observation).

- [ ] **Step 1: Write the failing tests.** Use `tmp_path` trees modelled on the real healthy snapshot in the
  Global Constraints.
  - `test_healthy_is_ok`;
  - `test_ro_without_seen_is_down` (fresh monitor, `/dev/nvme0n1` mounted `ro` on `/data/media`);
  - `test_block_dev_missing_after_seen_is_down`;
  - `test_errors_count_increase_is_down`;
  - `test_preexisting_errors_not_down` (baseline 3, still 3, gives `ok`);
  - `test_ro_mount_is_down`;
  - `test_unmounted_after_seen_is_down`;
  - `test_no_nvme_is_absent`;
  - `test_force_flag_is_down`;
  - `test_cache_ttl`;
  - `test_oserror_counts_as_missing`.
- [ ] **Step 2: Run them.** Expect FAIL.
- [ ] **Step 3: Implement.** Plain reads; any `OSError` counts as missing.
- [ ] **Step 4: Run them.** Expect PASS.
- [ ] **Step 5: Commit** `c3_compat: SSD state detection`.

### Task 2: c3 callback for `selfdrived.not_running_filter`

**Files:**
- Create: `plugins/c3_compat/recording_filter.py`
- Modify: `plugins/c3_compat/plugin.json` (`"selfdrived.not_running_filter": {"module": "recording_filter", "function": "on_not_running_filter", "priority": 50}`)
- Test: `plugins/c3_compat/tests/test_recording_filter.py`

**Interfaces:**
- Consumes: the hook from Task 0.
- Produces:
  - `RECORDING_PROCS`;
  - `on_not_running_filter(current: frozenset[str]) -> frozenset[str]`: returns `frozenset(current - RECORDING_PROCS)`;
  - it logs `cloudlog.event("c3_recording_filter", suppressed=sorted(current & RECORDING_PROCS))` once per
    change of the suppressed set;
  - on any internal exception it returns `current` unchanged.
  - No SubMaster and no SSD state: the hook already runs on selfdrived's own fresh managerState.

- [ ] **Step 1: Write the failing tests:**
  - `test_filter_removes_recording_procs`;
  - `test_filter_keeps_driving_procs` (`{"loggerd", "modeld"}` gives `{"modeld"}`);
  - `test_filter_empty_input`;
  - `test_logs_once_per_change`;
  - `test_never_raises` (cloudlog patched to raise, so it returns its input);
  - `test_plugin_json_registers_hook`.
- [ ] **Step 2: Run them.** Expect FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them.** Expect PASS.
- [ ] **Step 5: Check by code reading and report** (no code change):
  - (a) whether hardwared's free-space check (statvfs on `/data/media/0/realdata`) or any other event can
    fire when the SSD fs is aborted or vanished;
  - (b) whether speedlimitd (OSM under `/data/media/0/osm`) survives I/O errors without crashing.
  - Report file:line evidence. Do not widen the filter.
- [ ] **Step 6: Commit** `c3_compat: drive without recording processes`.

### Task 3: UI indicator (onroad icon, offroad banner)

**Files:**
- Create: `plugins/c3_compat/ssd_overlay.py`
- Modify: `plugins/c3_compat/plugin.json`. Add:
  - `ui.render_overlay` → `ssd_overlay.on_render_overlay` (priority 70)
  - `ui.pre_end_drawing` → `ssd_overlay.on_pre_end_drawing` (priority 70)
- Test: `plugins/c3_compat/tests/test_ssd_overlay.py`

**Interfaces:**
- Consumes:
  - `SsdMonitor` (Task 1);
  - `RECORDING_PROCS` (Task 2);
  - `ui_state.sm["managerState"].processes`, already subscribed in the UI.
- Produces:
  - `recording_down(procs) -> bool`: some proc in RECORDING_PROCS has `shouldBeRunning` and not `running`.
  - `indicator(ssd_state: str, rec_down: bool, started: bool) -> str | None`. Returns:
    - `"red"` if `down`;
    - `"grey"` if `rec_down` and `started`;
    - otherwise `None`.
  - `on_render_overlay(default, content_rect)` and `on_pre_end_drawing(default)`. The offroad banner draws
    only when `not ui_state.started` and the state is red. Both return `default` and never raise.

- [ ] **Step 1: Write the failing tests:**
  - indicator truth table: `test_indicator_red_onroad`, `test_indicator_red_offroad`,
    `test_indicator_grey_onroad`, `test_indicator_none_offroad_grey`, `test_indicator_absent_is_none`;
  - `test_recording_down_any_proc` (uploader down counts);
  - draw-path smoke per state with `pyray` mocked (`test_draw_red`, `test_draw_grey`,
    `test_draw_nothing`: assert draw calls were or were not made);
  - `test_overlay_never_raises`;
  - `test_module_import_has_no_ui_imports`;
  - `test_banner_bounded` (the banner rect height is at most 120 px and it is drawn once per frame);
  - `test_plugin_json_registers_ui_hooks`.
- [ ] **Step 2: Run them.** Expect FAIL.
- [ ] **Step 3: Implement.**
  - A vector SSD glyph plus a label, following `speedlimitd/ui_overlay.py`.
  - Colours: red `(201, 34, 49)`, grey `(150, 150, 150)`.
  - **Placement** must avoid all of:
    - the MAX/set-speed block and the speed-limit sign (top-left);
    - the experimental-mode button (top-right);
    - the driver-monitoring icon (bottom-left);
    - the `screen_capture` icon;
    - `ui_mod/road_info_overlay.py`.
  - State the rect in the report.
- [ ] **Step 4: Run them.** Expect PASS.
- [ ] **Step 5: Commit** `c3_compat: SSD/recording indicator`.

### Task 4: Health report, state-change log, docs
**Files:** `plugins/c3_compat/compat.py` (`on_health_check`), `README.md`, `DESIGN.md`,
`tests/test_compat.py`.
- [ ] **Step 1: Write the failing tests:**
  - `test_health_reports_ssd_ok`;
  - `test_health_warns_when_ssd_down` (status `"warning"`, warning `"SSD lost (<reason>) - reboot to recover"`);
  - `test_ssd_state_logged_once_per_change` (ok, ok, down, down, ok gives 3 `c3_ssd_state` events).
- [ ] **Step 2: Implement** `result["ssd"]`, `result["ssd_reason"]`, the warning and the change-only cloudlog.
  Run the full plugins suite (`PYTHONPATH= uv run pytest -q`): no new failures.
- [ ] **Step 3: Docs.**
  - README: what the icons mean; recovery needs a reboot (spike: the SMMU will not re-attach); the release
    note "C3: a logging failure (loggerd / SSD) no longer blocks or ends engagement; an icon shows instead."
  - DESIGN.md: the hooks, RECORDING_PROCS, the fail-safe rules and the detection signals.
- [ ] **Step 4: Commit** `c3_compat: SSD state in health check + docs`.

### Task 5: On-device verification (PM; needs the user's go to push and deploy)
- [ ] **Before deploying, record a rollback point:** the C3's `/data/plugins` HEAD and `/data/openpilot` HEAD.
  Rollback means: reset both to the recorded HEADs, run plugins `install.sh`, reboot.
- [ ] **Deploy** (after the user's go): push plugins `dev` and the catpilot hook commit to `origin/dev`, then
  deploy both (memory recipes). Catpilot deploy gotchas:
  - verify branch `dev` and `DisableUpdates=True`;
  - the c3_compat boot patches revert on `git reset --hard`, so reboot afterwards;
  - the manifest hooks changed, so plugind needs the reboot too.
- [ ] **Parked, ignition on, never moving, no real engagement:**
  - Baseline: `selfdriveState.engageable` and `onroadEvents`.
  - `sudo kill <loggerd pid>`. Expect:
    - `managerState` shows loggerd not running;
    - `onroadEvents` has no `processNotRunning`;
    - `selfdriveState.engageable` equals the baseline;
    - the grey icon shows (screenshot);
    - swaglog has `c3_recording_filter` and the upstream `process_not_running` with the full set.
  - Reboot. The icon is gone.
- [ ] **Red state:**
  - `touch /tmp/c3_ssd_force_down`. Expect the red icon onroad, the banner offroad (screenshots), and
    `c3_ssd_state down forced` in the swaglog.
  - Remove the flag. It clears within about 1 s.
- [ ] **Gate 2:** Director review with the evidence and screenshots. Then report to the user. The
  release-channel promotion is a separate user go. Watch the first real cold-start dropout's `c3_ssd_state`
  reason.

### Task 3b: Tap the red indicator to reboot (user request 2026-12-11, after the build)

**User decision:** the tap works **any time, with confirm**, including while driving and engaged. This
deliberately differs from stock Settings > Device > Reboot, which refuses while engaged. The user accepted that a
reboot at speed drops engagement and DCC for about 40 s.

**Files:** `plugins/c3_compat/ssd_overlay.py`, `tests/test_ssd_overlay.py`, README (one line).

**Interfaces:**
- **Taps:**
  - Only the **red** state is tappable: the onroad pill rect and the offroad banner rect. Grey is never tappable.
  - Onroad, register the pill rect every frame it is drawn red, with
    `openpilot.selfdrive.ui.onroad.overlay_zones.register_rect_zone(x, y, w, h)` (lazy import), so the tap
    does not toggle the sidebar.
  - A tap is a `gui_app.mouse_events` event with `left_released` inside the rect, the same as
    `speedlimitd/ui_overlay.py:_handle_tap`.
- **On tap:**
  - Push `ConfirmDialog("SSD lost. Reboot the C3 now?", "Reboot", callback=...)` with
    `gui_app.push_widget`. Lazy imports: `openpilot.system.ui.widgets.confirm_dialog.ConfirmDialog` and
    `openpilot.system.ui.widgets.DialogResult` (use the same import path as stock `device.py`).
  - On `DialogResult.CONFIRM`, set `Params().put_bool("DoReboot", True)`. This is the stock reboot path, which
    manager handles.
  - Cancel does nothing.
  - A module flag stops a second dialog from opening while one is up; the callback clears it.
- The reboot never happens without the confirm.

- [ ] **Step 1: Write the failing tests:**
  - `test_tap_red_opens_confirm`
  - `test_tap_grey_does_nothing`
  - `test_tap_outside_does_nothing`
  - `test_confirm_sets_do_reboot`
  - `test_cancel_does_not_reboot`
  - `test_no_second_dialog_while_open`
  - `test_red_onroad_registers_zone`
  - `test_tap_handler_never_raises`
- [ ] **Step 2: Implement.** Run c3_compat and the full suite. Expect PASS.
- [ ] **Step 3: Commit** `c3_compat: tap the red SSD indicator to reboot (confirm)`.
- **Task 5 addition:**
  1. With the force flag, tap, then Cancel. Expect no reboot.
  2. Tap, then Reboot, parked offroad. Expect the C3 to reboot, the flag cleared, and no red state after the boot.
