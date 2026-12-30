# Comma 3 Compatibility — Design & Implementation

Infrastructure plugin that lets the comma three (SoC: Snapdragon 845; internal
panda: STM32F4 "Dos" board; OS: AGNOS 12.8) run the current catpilot, which is
built against newer hardware and a newer AGNOS. Upstream openpilot's last release
for the comma three was v0.10.0; this plugin restores its support as a set of **idempotent
boot-time patches** applied to the deployed openpilot tree plus one runtime
health hook — no maintained fork, no source overlays of the affected files.

`plugin.json`: `id = c3-compat`, `type = hook`, `device_filter = ["tici"]`,
`min_openpilot 1.0.0` / `max_openpilot 1.0.99`, `params = {}` (no user params).
The boot patcher is written against the openpilot 1.0 tree; it carries no
paths for older releases (the 0.11.2 channel keeps its own copy of the plugin). The registered hooks are:

| hook | module.fn | priority |
|---|---|---|
| `device.health_check` | `compat.on_health_check` | 50 |
| `selfdrived.not_running_filter` | `recording_filter.on_not_running_filter` | 50 |
| `ui.render_overlay` | `ssd_overlay.on_render_overlay` | 70 |
| `ui.pre_end_drawing` | `ssd_overlay.on_pre_end_drawing` | 70 |

Everything else runs from `boot_patch.sh`, which is **not** invoked by plugind —
it is sourced by catpilot's `launch_chffrplus.sh` early in boot: after the
overlay swap and the plugin install (so the patcher that runs is the copy
`install.sh` just put in place), before the scons build:

```
launch_chffrplus.sh
  └─ install.sh (refreshes /data/plugins-runtime, pyzmq check), first-boot setup
  └─ source /data/plugins-runtime/c3_compat/boot_patch.sh "$DIR"   # unless .disabled present
       ├─ comma three only (devicetree "comma tici"); anything else: "Not a comma three", nothing patched
       ├─ pycapnp 2.1.0 pin, cache symlinks
       ├─ venv_sync.py --runtime-only   (sync the AGNOS 12.8 venv to uv.lock)
       ├─ raylib_patch.py               (CPU-rotating raylib comma backend into the venv)
       ├─ GPU/ION/DSP device permissions (kgsl-3d0 ...)
       ├─ stop/mask Weston, install weston-ready stub
       ├─ patch the openpilot tree (panda, pandad, spi, dfu, hardware, process_config, uninstall)
       ├─ copy src/ (AR0231 sensor, pandad USB transport, modem.py) into the tree + hook them in
       ├─ install the comma three kernel UAPI headers under /usr/local/include
       └─ disable SPI
  └─ build.py (builder.py, scons), manager …
```

A catpilot launcher that still sources the patcher before running `install.sh`
runs the previously installed copy, so there a patcher update takes effect one
boot after it is deployed.

`C3_COMPAT_FORCE=1` skips the comma-three check and `C3_COMPAT_TREE_ONLY=1` skips every
step that touches the device (sudo, mounts, systemd, `/usr/local`, `/dev`, the venv): the
tests run the real script on a scratch copy of the v1.0 tree that way. Every tree patch is
idempotent (a `c3_compat` marker or the code it adds), prints `Patched ...` / `Installed ...`
only when it wrote something, and on a missing anchor prints
`WARNING <file>: ... left untouched` and does not write the file at all.

The `.disabled` marker in the plugin's runtime dir is the only opt-out, and it
gates the boot patch at the launcher (`[ ! -f …/.disabled ]`). On a comma three
`install.sh` writes `.enforced` (`[[ -f /TICI ]]`), so the plugin is always-on
and grayed out in the Plugins panel — see **Enforcement** below.

## Enforcement

On TICI hardware `install.sh` touches `plugins-runtime/c3_compat/.enforced`. The
device does not run catpilot correctly without these patches (no panda, no cameras,
no UI, or an OOM reset in ~60 s on-road), so the plugin is treated as
must-stay-on. There is no user toggle. The `.disabled` escape hatch exists for
recovery/bring-up only and is honored by the launcher even when enforced. On
non-tici hardware the `device_filter` keeps the whole plugin dormant.

## Compatibility shims

Grouped by subsystem. Section numbers refer to `boot_patch.sh`.

### Python environment / AGNOS 12.8 (`venv_sync.py`, boot §2)

catpilot's `uv.lock` is resolved for the AGNOS 20 venv; the comma three is capped
at AGNOS 12.8 with a different, root-owned, read-only Python 3.12 venv at
`/usr/local/venv`. `venv_sync.py` makes that venv match whatever code was
deployed, by any path (COD update, manual `git checkout`, AGNOS reflash). It is the
one owner of the comma three's Python pins: nanobind (the msgq build), `raylib_nb`
(inside `comma-deps-raylib`), Cython, pyzmq and the rest all come from `uv.lock`,
never from a list in this plugin. pyzmq (the plugin bus, which openpilot 1.0 dropped from
its lock) is pinned in catpilot's `pyproject.toml`/`uv.lock`; COD's `requirements.txt` and
the plugins' `install.sh` check carry the same version, so nothing reinstalls anything else.

- Parses `/data/openpilot/uv.lock` (stdlib `tomllib`), walks the
  dependency graph from the root package `openpilot`, and evaluates PEP 508 environment
  markers for the C3 target (`sys_platform = linux`, `platform_machine =
  aarch64`, `cp312`) so macOS/Windows/PyPy-only packages are skipped. Unknown
  markers default to "install" (safe). `--runtime-only` (the boot mode) drops the
  dev/test/docs optional groups, but keeps the `comma-deps-*` wheels (upstream lists
  some only under optional groups) and the `build` extra of `msgq-ipc` (nanobind,
  scons): since 1.0 msgq is a nanobind extension that scons builds on the device. The root
  is found by name: the v1.0 lock lists `msgq-ipc` (which has a `build` extra) before
  `openpilot`, and the older "first package with optional dependencies" rule then walked a
  single package, silently.
- Selects only wheels compatible with `cp312` + `aarch64` + glibc linux (or
  `py3-none-any`, or `abi3` <= cp312; musllinux wheels are refused), batch-checks installed
  versions in one subprocess, then installs/upgrades the delta with
  `pip install --no-deps --no-cache-dir <wheel url>#sha256=<lock hash>` **into** the
  venv; pip verifies the `#sha256=` fragment and refuses a wheel that doesn't match
  `uv.lock` (no fragment when the lock entry has no hash).
- **Release payload.** A release checkout carries its wheels in `payload/wheels` next to
  `uv.lock`. A wheel there whose sha256 is the lock's is installed from the file
  (`--no-index`, pip checks the hash again); only what is missing or does not match comes
  from the network. No payload directory (`dev`, a PC): everything comes from the network. With a
  complete payload a stock AGNOS 12.8 venv is brought to the lock without any network; the same
  lookup serves the pycapnp pin (below) and `install.sh`'s pyzmq check
  (`--payload-wheel NAME==VERSION` prints the matching file, or nothing).
- **`--list-wheels [--lock uv.lock]`** prints as JSON (`name`, `version`, `url`, `sha256`) the
  wheels a payload needs: everything the boot sync may install plus pycapnp 2.1.0. The release
  builder calls it; a file's name in the payload is the URL's last part, percent-decoded. It fails
  rather than print a list with a hole (lock not pinning pycapnp 2.1.0, a wheel without a hash).
- **Offline-safe.** pip runs with `--timeout 15 --retries 1`. After the first network error
  (DNS, unreachable, timeout) nothing more is downloaded; payload wheels still install. The
  failure and the packages not even tried are logged (`Network unreachable: N package(s) not
  installed`), the result says `offline`, no cache is written and boot goes on. The next boot
  retries.
- Wraps the install in `mount -o remount,rw /` ... `remount,ro /` (root FS is
  sealed read-only — see Device notes; re-sealed in a `finally`), and sets `TMPDIR` to a root-FS path
  because AGNOS `/tmp` is a 150 MB tmpfs and pip can't `os.rename()` across
  filesystems.
- **Fast path**: after a successful sync, the SHA-256 of `uv.lock` and a venv
  fingerprint — the `st_mtime_ns` of the venv's `site-packages` directory, read
  after the installs — are cached in `plugins-runtime/c3_compat/data/.venv_synced_hash`
  (`data/` is the one part of the runtime dir `install.sh` keeps across its
  every-boot reinstall). The sync is skipped (<100 ms) only when both match. pip
  adding/removing a package or dist-info dir changes the mtime, and an AGNOS reflash
  (which resets the venv but not `/data`) puts back the image's value, so the
  persistent cache can't hide a changed venv. If `site-packages` can't be stat'ed
  the fast path is never taken; a cache file in the old hash-only format is a miss.
- The native libraries scons links (`comma-deps-*` wheels: capnproto, ffmpeg,
  libusb, ...) are ordinary `uv.lock` packages and are installed by
  the same sync.

Supporting boot patches:

- **cache symlinks** — `~/.cache/pip` and `~/.cache/tinygrad` → `/data/cache/`.
  `/home` is a 100 MB overlay that the tinygrad model-compile cache and pip cache
  would fill.
- **GPU / ION / DSP permissions** — `chgrp gpu` + `chmod 660` on `/dev/kgsl-3d0`,
  `/dev/ion`, `/dev/adsprpc-smd`. openpilot 1.0's `agnos_init` no longer sets them (AGNOS 16+
  does it in udev); on AGNOS 12.8 udev sometimes loses the race with the launcher and modeld's
  tinygrad QCOM runtime then cannot open the GPU.
- **PATH/PYTHONPATH for scons** — no longer patched here: catpilot's `launch_env.sh` puts
  `/usr/local/venv/bin` on PATH and `launch_chffrplus.sh` (AGNOS < 16 block) adds the capnproto
  wheel's `capnpc`, the venv site-packages and `opendbc_repo`.
- **msgfmt stub and multilang patch** — gone: 1.0 reads the `.po` files directly, there is no `.mo`
  step.

### pycapnp / messaging-layer memory leak (boot §1b, `venv_sync` SKIP set)

pycapnp 2.2.2 leaks ~6 MB/s in `Event.new_message()` (≈666 k objects / 10 s). On
the comma three's 3.6 GB RAM this reaches OOM and triggers a panda SOM reset in
~60 s on-road. pycapnp 2.1.0 (the version openpilot 0.10.3 shipped) has no such
leak. `boot_patch.sh` installs 2.1.0 whenever the venv has another version (remount rw →
pip → remount ro), from the payload wheel when its sha256 is `uv.lock`'s, else from the
index. `pycapnp` is in `venv_sync`'s `SKIP_PACKAGES`: this pin is its one owner. This is the
messaging-layer fix; there is no separate MSGQ patch in this plugin.

### Display — DRM instead of Wayland/Weston (boot §5)

The comma three renders the UI directly on `/dev/dri/card0`, not through the
Wayland/Weston compositor AGNOS 12.8 starts. openpilot 1.0 draws the UI on the CPU
(`raylib_nb`, `comma-deps-raylib` post115): its "comma" backend blits the software
framebuffer to DRM. There is no EGL/GLES any more, so the old Adreno-linked backend swap
(`raylib_drm/`, patchelf'd `DT_NEEDED` entries) is gone with the render texture.

- **`NO_MASTER=1`** — exported by catpilot's `launch_env.sh` for AGNOS < 16: the backend gets its DRM
  fd from a broker (`magic`, `/tmp/drmfd.sock`, AGNOS 19) and otherwise opens `/dev/dri/card0` itself
  only when `NO_MASTER` is set. No broker on AGNOS 12.8. Touch is `/dev/input/event2` (Samsung
  Touchscreen here), backlight `panel0-backlight`, `som_id` 8 → 90° rotation.
- **§2b screen library (`raylib_patch.py`, `raylib_cpu_rotate/`)** — the backend turns the landscape
  frame into the portrait panel with the Qualcomm `sde_rotator` (`/dev/video2`), whose jobs all fail on
  AGNOS 12.8 (`sde_smmu_attach ... err:-28`): with the wheel's library the screen stays on the boot
  logo. `comma-cpu-rotate.patch` (commaai/raylib `eed0793`) rotates on the CPU instead (NEON, ~8 ms a
  frame). The built `_raylib_comma.abi3.so` ships as `.xz` (`*.so` is in Git LFS here, and the release's
  git bundle cannot carry LFS), with its sha256, the source patch and `build_c3.sh`. It is a modified
  raylib (zlib licence; the wheel keeps the notices in `raylib_nb/licenses/`).
  After every `venv_sync`, `raylib_patch.py` replaces the venv's file only when its sha256 is that of
  the file in the `comma-deps-raylib` wheel pinned in `uv.lock` (`.orig.sha256`; `wheel.sha256` names
  the wheel and a test compares it with catpilot's lock). Already patched: nothing happens, no
  remount. Any other file, or none: one warning, left alone. The write is a copy next to the target,
  read back, synced and renamed over it, with `/` rw only meanwhile and re-sealed also on failure.
  A new raylib pin therefore needs a rebuild, or the screen stays blank and the log says why.
- **`RAYLIB_COMMA_CPU_ROTATE=1`** — exported by `boot_patch.sh` on the comma three and inherited by the
  manager: the patched library skips the rotator. `2` rotates the other way; a value already set wins.
- **§5 Weston** — `systemctl stop weston` + `mask weston` so the UI can take DRM
  master. The stock `weston-ready.service` is replaced with a `oneshot` /
  `RemainAfterExit=yes` `/bin/true` stub: AGNOS `comma.sh` polls
  `systemctl is-active weston-ready` up to ~200×; a masked service stays
  "inactive" (28 s timeout), the stub reports "active" immediately (~1 s boot).
- **§5b Uninstall (`stock_weston.sh`)** — AGNOS 12.8's own screens need Weston and the image's own
  `raylib`: `comma.sh` waits for `weston-ready` and runs `/usr/comma/reset` and `/usr/comma/setup`, Python
  apps that `import pyray` from `/usr/local/venv` (`raylib` 5.5.0.2, a Wayland client). The venv is on the
  rootfs and survives the reset, and `venv_sync` installs `comma-deps-raylib` over four of those packages'
  files, after which both screens die at import. So `hardware.py`'s `uninstall()` is patched to run the
  script after it sets `/data/__system_reset__`:
  1. unmask Weston, remove the stub, re-enable the stock `weston` and `weston-ready` units (a later
     catpilot boot masks them again);
  2. `raylib_patch.py --restore-stock`: put back `raylib/{__init__,version,colors,defines,enums}.py` and
     `pyray/__init__.py` from `raylib_stock/` (the 12.8 image's files, xz, one sha256 each; origin and
     licence in `raylib_stock/NOTICE`). Only when the venv's `raylib/_raylib_cffi*.so` is the image's own
     (`stock_so.sha256`), which these files belong to. Every file is checked before the first write, each
     is replaced atomically and its stale `.pyc` removed, `/` is re-sealed, and the step has a 30 s limit.
     A failure is a log line; the uninstall goes on.

  Nothing else is rolled back: the other packages the screens import (numpy, cffi, pycapnp, pyzmq, Pillow,
  setproctitle ...) stay at the versions `venv_sync` installed, and the image's screens start with them
  (checked on x86_64 with comma's x86_64 build of the same `raylib`, not on the device). catpilot 1.0, its
  plugins and COD never import `pyray` / `raylib`, so a cancelled reset boots normally with the stock
  files; catpilot 0.11.2 does import them, and its UI would not start on them.

  **Known limits.**
  - A reset that AGNOS starts at boot (more than 4 fingers on the screen, unmountable userdata) runs
    before any catpilot code, with Weston masked and the wheel's files in the venv: its screen cannot
    draw. Recovery is reflashing AGNOS 12.8.
  - A device that ran catpilot 0.11.1 or older and was not reflashed since has that release's DRM build
    where the image's `.so` was. The restore says so and writes nothing; the screens cannot draw after
    uninstall.

  **Checking the screens without resetting** (comma three on the desk, running catpilot 1.0, ssh as
  `comma`). `setpriv --no-new-privs` is what makes it safe: erase, reboot and power off all go through
  `sudo`, which then refuses. Never run a screen without it, never add `--format` or `--recover`.

  ```bash
  sha256sum /usr/local/venv/lib/python3.12/site-packages/raylib/_raylib_cffi.cpython-312-aarch64-linux-gnu.so  # 0d412b67..., else stop
  setpriv --no-new-privs sudo -n true; echo $?                  # must not be 0, else stop
  cp -p /data/continue.sh /tmp/continue.sh.keep
  bash /data/plugins-runtime/c3_compat/stock_weston.sh
  sudo systemctl stop comma && sudo systemctl start weston weston-ready
  env -u PYTHONPATH XDG_RUNTIME_DIR=/var/tmp/weston setpriv --no-new-privs timeout 30 /usr/local/venv/bin/python3 /usr/comma/reset
  env -u PYTHONPATH XDG_RUNTIME_DIR=/var/tmp/weston setpriv --no-new-privs timeout 30 /usr/local/venv/bin/python3 /usr/comma/setup
  cmp /data/continue.sh /tmp/continue.sh.keep && echo unchanged
  sudo reboot                                                   # back to catpilot; do not touch the screen while it boots
  ```

  - reset: `Cancel` quits. `Confirm` twice would wipe the NVMe and userdata; here every step is refused,
    it shows `Reset failed`, and its `Reboot` button does nothing.
  - setup (on desk power it opens on `Low Voltage`): `Power Off` is refused, `Continue` goes on. Later
    pages act without `sudo` (`openpilot` can rewrite `/data/continue.sh`, the Wi-Fi page can join and
    forget networks): touch nothing past the first page.
  - If Weston does not start or the catpilot UI stays on screen, a UI process still holds the display:
    find it with `pgrep -af ui`, stop that PID, start Weston again.
- `launch_env.sh` itself is no longer patched: it carries no Wayland block and exports `NO_MASTER`.

### Audio — no patch

Upstream applies one amplifier `CONFIG` list on every device (no per-device
dict since openpilot 0.11.1), so the comma three needs no amplifier patch.

### Panda — STM32F4 / Dos board (boot §8/8b/9b/9c/10/11/12/13)

Upstream removed STM32F4 support (only STM32H7 red panda / tres / cuatro remain);
the comma three's internal panda is an F4 on `HW_TYPE_DOS` (0x06). Boot re-teaches
the panda library and pandad about F4:

- **§8 panda library** — adds `F4Config` + `McuType.F4` to `constants.py`; adds
  `HW_TYPE_DOS`, `F4_DEVICES`, extends `SUPPORTED_DEVICES` / `INTERNAL_DEVICES`,
  and restores `get_mcu_type()` in `__init__.py`.
- **§8b version check skip** — `ensure_version` short-circuits for F4 (its
  firmware's packet versions are older than the library's) instead of raising
  "Reflash panda". That does not make the health packet parse: see §9c.
- **§9b pandad.py** (`panda_ready()` / `flash_panda()` via DFU, bare `./pandad`) —
  on tici: no `HARDWARE.reset_internal_panda()` each pass (the USB
  re-enumeration outruns `panda_ready`'s 1 s wait), an F4 passes `panda_ready()`
  without the H7 `up_to_date()` check (there is no F4 image in the tree; the BMW
  plugin owns that firmware), and `flash_panda()` — BOOT0 → DFU → recover + flash
  the **H7** image — is never reached (retry instead). Before starting native
  `pandad`: a 2 s USB-settle `sleep` so it can claim the device, and
  `BOARDD_SKIP_FW_CHECK=1`; after it exits non-zero: a crash backoff (5 s × crash
  count, capped at 60 s) so a `pandad` crash-loop can't cascade into a SOM reset /
  red-LED hang. All four anchors or none.
- **§9c pandad.py lost-heartbeat check** — at start pandad.py reads
  `Panda.health()["heartbeat_lost"]` to set `PandaHeartbeatLost`. The F4 answers
  with the v16 health packet, which the Python library reads with its own layout
  (§8b only skips the version check), so that field would be an unrelated bit.
  The check is skipped for an F4. Applied on top of §9b, with its own marker.
- **§10–12 SPI off (USB-only)** — native `pandad`'s SPI protocol is
  incompatible with the F4 and crash-loops on it. Boot `chmod 000
  /dev/spidev0.0`; `spi.py` maps the resulting `PermissionError` from its
  `open(DEV_PATH)` → `PandaSpiUnavailable` (a `PandaSpiException`, which 1.0's
  `dfu.py` `spi_connect()` / `spi_list()` already catch), and `dfu.py`'s `spi_list()` handler is
  additionally broadened to `except Exception` (anchored on its body: 1.0 has the same
  `except PandaSpiException:` earlier in `spi_connect()`), so the Python panda code cleanly falls back to
  USB. Native `pandad` gets its USB transport from §16.
- **§13** — clears `panda/python/__pycache__` so the patched sources take effect.

### Native device type (boot §19)

openpilot 0.11.2 dropped `tici` from `HardwareComma::get_device_type()`'s map
(`common/hardware/comma/hardware.h`; still dropped in 1.0), so native pandad asserted right after connecting to
the panda (`Assertion it != device_map.end()`); loggerd/camerad would follow. §19 restores
the 0.11.1 entries: `{"tici", TICI}` in the map, IR LEDs left alone on tici (as on tizi), and
loggerd.h's livestream encoder size for tici = tizi's 1152x720 (same 1928x1208 road camera).

### Compiled comma-three support (boot §15–18, `src/`)

**F4 health packet (§16c, `src/pandad/health_f4.h`).** The BMW plugin's F4 firmware answers USB 0xd2 with
health v16 (58 bytes: uint32 voltage/current, one byte per boolean, float interrupt load). 0.11.2's
`health_t` (unchanged in 1.0 apart from one new flag bit) is 48 bytes with uint16 voltage/current and a `flags_pkt` bitfield, so a straight read shifts
every field after `uptime`: ignition_line landed in safety_param, flags were read out of faults_pkt
(always 0) and the car never went onroad (first 0.11.2 drive attempt: VBAT 15.3 V, ignitionLine False,
safety 'silent', alternativeExperience 4864 = harness/safety bytes). `Panda::get_state()` now reads
`health_f4_t` on a dos panda and `health_from_f4()` assembles the 0.11.2 struct (flags from the booleans,
interrupt load scaled to uint8, sound level/temperature 0). Host-compiled tests: `tests/test_health_f4.py`.
The Python library (`Panda.health()`) is not taught the v16 layout: §8b only skips its version check, so
on the F4 its fields after `uptime` are wrong. Its one on-device caller, pandad.py's lost-heartbeat check,
is skipped for the F4 (§9c).

The F4's `faults_pkt` bits keep the old firmware's numbering; 1.0 added fault types in the middle of the
cereal `PandaState.FaultType` enum, so a set fault can show under a different name in `pandaStates`. Only
`relayMalfunction` (bit 0, unchanged) is acted on by openpilot.

**AR0231 BPS IO-config blob (§15, `src/camerad/bps_cfg_ar0231.inc`).** 0.11.2's auto-generated
`cameras/bps_blobs.h` ships `bps_cfg[1]` (cereal `ImageSensor::ar0231`) as an empty placeholder.
The cabin camera runs the BPS/ICP pipeline, so `configICP()` handed the ICP firmware an all-zero
IO config: A5 watchdog 3 ms after the firmware download, `SFR: Assertion Failure ... hlssr.c`,
acquire timeout, `assert(h)` in camerad. §15 writes 0.11.1's 768-byte entry back (the OX03C10
entry is byte-identical across the two releases, so the blob format is unchanged).

Four pieces of comma-three support were never boot patches: upstream removed
them with the comma three and catpilot carried them as in-repo C++ (commit
`7a4e44e1f`) until the openpilot 0.11.2 rebase dropped that commit. Since
0.11.2 they live here: the plugin ships the sources under `src/` and boot copies
them into the tree before scons runs, with the hooks applied as text patches on
the stock files (guarded by `c3_compat` markers like every other section).

- **§15 camerad AR0231** — the comma three's image sensor; 0.11.2 ships only
  the 3X/four sensors (OS04C10, OX03C10). `src/camerad/ar0231.cc` +
  `ar0231_registers.h` are copied into `system/camerad/sensors/`; hooks: the
  `SConscript` source list, the class declaration in `sensor.h`, AR0231 first in
  `spectra.cc::openSensor`, the encoder-aligned NV12 buffer size in
  `camera_common.cc` (Venus needs more than `VENUS_BUFFER_SIZE` above 1344 px),
  and the AR0231 exposure target / wide-camera AE rectangle in `camera_qcom2.cc`.
  1.0 removed `SensorInfo::registers_offset` / `stats_offset` (nothing read them) and the stop
  register arrays; `ar0231.cc` no longer sets the two offsets. Camerad's 1.0 frame sync additionally
  requires each camera's frames to arrive one 50 ms period apart (+-0.2 ms) before it syncs.
- **§16 pandad over USB** — 0.11.2's native `pandad` is SPI-only
  (`PandaSpiHandle`; `Panda::list()` is the SPI list) and §10 blocks SPI.
  `src/pandad/panda_usb.cc` is a libusb `PandaUsbHandle`; `panda_comms.h` gains
  a `PandaCommsHandle` base that both transports implement, `Panda` holds the
  base, connects USB first and falls back to SPI, and lists USB then SPI pandas.
  SConstruct links only libraries a vendored package provides, so `libusb` joins
  `pkg_names` (the comma-deps-libusb wheel from uv.lock supplies include + lib
  dirs; the 1.0 line has no `zeromq` entry any more) and the pandad `SConscript` adds `panda_usb.cc` and
  `usb-1.0`. 1.0 deleted `Panda::connected()` / `comms_healthy()` and the `check_connected()` exit in
  pandad.cc (SPI never reports an unplug); with USB the panda can vanish, so the patch puts
  `Panda::connected()` back (the USB handle sets it on `LIBUSB_ERROR_NO_DEVICE`) and
  `check_connected()` on pandad's two loops: pandad exits and `pandad.py` starts a fresh one. 1.0 also sends
  CAN with the default `bulk_write` timeout (0 = block forever) where 0.11.2 passed 5 ms: the USB handle
  keeps a 5 ms bound so a full panda TX buffer cannot stall the send thread under `hw_lock`.
  `comms_healthy` (USB RX overflow) is no longer consulted by pandad.
- **§17 loggerd v4l_encoder** — on AGNOS 12.8 the VIDC device node exists
  before the Venus firmware is loaded; the stock constructor asserts on the
  first failed `VIDIOC_QUERYCAP` and encoderd crash-loops at boot. The open is
  retried every 500 ms for ~15 s instead.
- **§20 modem** — 1.0 deleted `common/hardware/comma/modem.py` and its manager process (AGNOS 20.1
  runs the modem itself). AGNOS 12.8 does not, and `hardware.py` reads the `/dev/shm/modem` state that
  process writes (network type, IMEI, ICCID, data usage, modem temperature). `src/modem/modem.py` is the
  0.11.2 file byte for byte; boot copies it back and re-adds `PythonProcess("modem", ...,
  always_run, enabled=COMMA_HARDWARE)` to `process_config.py`.
- **§18 kernel UAPI headers** — 0.11.2 takes the Qualcomm camera/video headers
  from the system (#37993): `media/cam_*.h`, `media/msm_camsensor_sdk.h`,
  `media/msm_media_info.h`, the VIDC control IDs in `linux/v4l2-controls.h`, and the ION
allocator headers `linux/ion.h` + `linux/msm_ion.h` that msgq's `visionbuf_ion.cc` needs (ION left
mainline Linux in 5.11, so Ubuntu's headers never had them).
  AGNOS 16+ has them in `/usr/include`; AGNOS 12.8 has none of `media/` and the
  stock Ubuntu `v4l2-controls.h`. `src/linux_include/` carries the comma three
  kernel's own set (the 0.11.1 `third_party/linux/include` files camerad built
  against there), installed under `/usr/local/include`, which the compiler
  searches before `/usr/include`, so no build-system change is needed.

Verified off-device against the 1.0 tree: the patched `pandad` builds and links on x86 with scons (USB
handle, F4 health, `libusb` from the vendored wheel); `tests/test_boot_patch_v10.py` runs the whole
script on a scratch copy of the tree (every patch applies, a second pass changes nothing, a missing anchor
warns and leaves its file byte-identical) and syntax-checks the patched C++. Earlier: `spectra.cc`, `camera_qcom2.cc`, `camera_common.cc`, `ar0231.cc`
and `v4l_encoder.cc` pass `clang++ -fsyntax-only` with the §18 header set
(camerad itself only builds for `comma_arm64`). The device build is the gate.

Build-system items also handled: the comma-deps-* wheels (venv_sync installs
them from uv.lock); the capnproto wheel's `capnpc` first on PATH is the launcher's job.

Dropped with 1.0: `QCOM_PRIORITY=12` (launch_env.sh used it to let the GPU-drawn UI preempt the models;
the UI is drawn on the CPU now and tinygrad's KGSL context priority is fixed), the msgfmt stub, the
multilang `.mo` patch, the Wayland/`launch_env.sh` patches and the Adreno-relinked raylib backend.

## Runtime hook — `compat.py`

`device.health_check` → `on_health_check(acc, **kwargs)` is called periodically by
plugind; its result dict is merged into the accumulator and published to the
plugin bus (captured into rlogs by bus_logger). It:

- reads AGNOS version (`/VERSION`) and device type
  (`/sys/firmware/devicetree/base/model` → tici / tizi / mici),
- reads `pandaStates[0].pandaType` via a cached `SubMaster`, and warns if a tici
  doesn't report a Dos (F4) panda (the plugin only loads on tici, see `device_filter`),
- reports the NVMe SSD state (`ssd`, `ssd_reason`, see the SSD section below).

On its first call (`log_startup_info`, once per plugind run) it also logs
AGNOS/device through `cloudlog`, warns if AGNOS major > 13 on a tici, and — because
`updated` never runs under `DisableUpdates=True` — populates
`UpdaterCurrentDescription` from git so the Software panel still shows a version
string (version from `openpilot/common/version.h`). The module does nothing at
import time: every process that runs plugin hooks imports it, and only plugind
dispatches `device.health_check`. This hook is diagnostic only; it does not gate
anything.

## SSD health and recording-only failures (`ssd_health.py`, `recording_filter.py`, `ssd_overlay.py`)

Why: the NVMe SSD (`/data/media`) sometimes drops off the PCIe link after a cold
start. ext4 aborts, loggerd dies, and upstream selfdrived raises
`processNotRunning` (NO_ENTRY when disengaged, SOFT_DISABLE when engaged). A
logging failure must not take the driver's engagement away, and the driver
should see that the SSD is gone. Always on for every C3, no toggle.

**Detection (`ssd_health.SsdMonitor`, passive only).** It reads
`/sys/fs/ext4/nvme0n1/errors_count`, the existence of `/sys/block/nvme0n1`, and
`/proc/mounts`. It never touches a file under `/data/media` (a read on a dead
filesystem can hang in D state) and never reads PCI config space. Each process
(UI, plugind) holds its own monitor, cached for 1 s. `seen` latches once the
block device exists and `/dev/nvme0n1` is mounted rw on `/data/media`; the
`errors_count` of the first read is the baseline. Rules in order:

1. `/tmp/c3_ssd_force_down` exists: `down` ("forced", an on-device test switch,
   cleared by a reboot; honoured by the UI and plugind, not by the filter)
2. `/dev/nvme0n1` mounted `ro` on `/data/media`: `down` ("mounted ro"); needs no
   `seen`, in case a dropout ever ends in a ro remount
3. seen and `/sys/block/nvme0n1` gone: `down` ("nvme0n1 missing")
4. `errors_count` above the baseline: `down` ("ext4 errors")
5. seen and the mount gone: `down` ("not mounted")
6. never seen: `absent` (a C3 without an NVMe gets no icon, no banner)
7. otherwise `ok`

**Limitation: a process that starts after the dropout reports `absent`.** The
dropout evidence shows an umount and no ro remount, so there is no `seen` latch to
lose and nothing left to read: a UI or plugind started after the SSD is gone sees
no block device and no mount, and reports `absent`. Only the UI/plugind that were
running at the dropout show red (and tap-to-reboot). After a UI restart the only
indicator is the grey "Not recording" (loggerd down), onroad only; there is no
red icon or banner until the next reboot restores the SSD.

The failed-state signature (journal abort, then `errors_count` and the ro
remount) is kernel-code reasoning, not yet observed; the first real dropout's
`c3_ssd_state` reason is the evidence. There is no recovery in userspace: the
SMMU never releases the device, so a reboot is the only fix.

**Filter (`selfdrived.not_running_filter`, catpilot hook).** selfdrived calls it
right after computing `not_running` and logging `process_not_running` (which keeps
the full set), before adding `processNotRunning`. The callback
`on_not_running_filter(current)` returns `current - RECORDING_PROCS`, with
`RECORDING_PROCS = {loggerd, encoderd, deleter, uploader}` (a closed list:
nothing is added without the user's approval). When the filtered set is empty
the upstream `else` branch (camera checks) and the comm catch-all run as
upstream. A driving process down together with loggerd keeps the full event.
Fail-safe rules: the catpilot call site accepts the result only if it is a
`set`/`frozenset` and a subset of the original, otherwise it uses the original;
any exception in the chain returns the unfiltered set (`hooks.run` default); the
callback also catches internally and returns its input. It logs
`c3_recording_filter` (suppressed set) once per change.

**UI (`ssd_overlay.py`).** Silent, no flashing. Red `down` -> "SSD lost - reboot
to recover"; grey (`ssd` not down, a RECORDING_PROC `shouldBeRunning` and not
`running` in `managerState`, onroad only) -> "Not recording". Onroad the icon is
a pill in the top-right corner, where the experimental-mode button sat before openpilot 1.0 removed it (`ui.render_overlay`);
offroad, red only, a 48 px banner across the top margin right of the sidebar
(`ui.pre_end_drawing`). Red only is tappable: the stock `ConfirmDialog`
("SSD lost. Reboot the C3 now?"; while engaged: "openpilot will disengage
immediately - hold the wheel. Reboot the C3 now?") and, on confirm, `Params().put_bool("DoReboot", True)`;
allowed while engaged (user decision, unlike stock Settings), never without the
confirm. The onroad pill is registered every frame as an overlay zone so the tap
does not toggle the sidebar; a module flag blocks a second dialog. While the UI is
started the dialog closes itself after 10 s like Cancel (only the top widget is
rendered, so an open dialog hides the road view and alerts); offroad it stays.
A confirmed reboot logs `c3_ssd_reboot` (engaged, started) to swaglog, which
lives on /data and survives the SSD loss, just before `DoReboot` is set. All UI
imports are lazy.

**Health check.** `on_health_check` adds `ssd` and `ssd_reason` to the result,
warns `SSD lost (<reason>) - reboot to recover` (status `warning`) when down, and
logs a `c3_ssd_state` cloudlog event on every state change.

## watchdog.sh (standalone diagnostic)

`watchdog.sh` snapshots vitals (uptime, `free -m`, top CPU/MEM, thermals, GPU
busy%, panda USB, filtered dmesg) to `/data/crash_diag/vitals.log` every 60 s and
a filtered `dmesg` to `dmesg_current.log` every 10 min (WiFi RCPI spam is grepped
out so it doesn't flood the ring buffer). **Note:** in the current tree nothing in
`boot_patch.sh` or the launch chain starts it — its header documents a manual
`setsid /data/plugins-runtime/c3_compat/watchdog.sh &`. Treat it as an on-demand
diagnostic tool, not an always-running service, unless it is wired up elsewhere.

## Files

```
c3_compat/
  plugin.json      # manifest: type=hook, device_filter=[tici], the hook table above
  boot_patch.sh    # all boot-time patches (sourced by launch_chffrplus.sh)
  venv_sync.py     # uv.lock → AGNOS 12.8 venv synchronizer
  raylib_patch.py  # venv raylib files: the CPU-rotating comma backend at boot, AGNOS's .py files at uninstall
  raylib_cpu_rotate/  # that library (.xz), sha256 files, source patch, build_c3.sh
  raylib_stock/    # AGNOS 12.8's raylib/pyray .py files (.xz), sha256 files, NOTICE, LICENSE
  stock_weston.sh  # uninstall: give AGNOS's screens back their Weston and raylib files
  compat.py        # device.health_check hook + startup logging + SSD state
  ssd_health.py    # SsdMonitor: SSD ok/down/absent from sysfs/procfs
  recording_filter.py  # selfdrived.not_running_filter callback
  ssd_overlay.py   # onroad icon + offroad banner
  watchdog.sh      # on-demand vitals/dmesg snapshotter → /data/crash_diag/
  src/camerad/     # AR0231 sensor driver (ar0231.cc, ar0231_registers.h) -> system/camerad/sensors/
  src/pandad/      # panda_usb.cc (libusb PandaUsbHandle), health_f4.h (F4 health v16) -> selfdrive/pandad/
  src/modem/       # modem.py (0.11.2's, deleted upstream in 1.0) -> common/hardware/comma/
  src/linux_include/  # comma three kernel UAPI headers (media/*.h, linux/{ion,msm_ion,v4l2-controls}.h) -> /usr/local/include
  __init__.py      # package marker (empty; the tests import plugins.c3_compat.*)
  tests/test_compat.py
  tests/test_ssd_health.py, test_recording_filter.py, test_ssd_overlay.py
  tests/test_venv_sync.py, tests/test_boot_patch_v10.py
  tests/test_boot_patch_system.py, tests/test_raylib_patch.py, tests/test_raylib_restore.py
  tests/test_health_f4.py   # host-compiles src/pandad/health_f4.h
```

## Params / caches

No user params (`plugin.json params = {}`). The only state the plugin keeps is
`data/.venv_synced_hash` in its runtime dir (`/data/plugins-runtime/c3_compat/`):
the last-synced uv.lock hash plus the venv fingerprint (see the venv_sync fast path).
It lives in `data/` because `install.sh` deletes and re-copies the rest of the
runtime dir on every boot. Path resolution goes through `config.py`
(`OPENPILOT_DIR`, `PLUGINS_RUNTIME_DIR`, `plugin_data_dir`).

## Device notes

- **Root FS is sealed read-only.** Every venv write (venv_sync, pycapnp
  downgrade, the screen library) does `mount -o remount,rw /` … work …
  `mount -o remount,ro /`, and re-seals in a `finally`/guard. The venv is
  root-owned, so installs go through `sudo`.
- **Persistence.** The systemd changes (Weston mask, `weston-ready` stub) and the
  cache symlinks persist across reboots and are re-checked idempotently each
  boot; the openpilot-tree source patches are re-applied after every overlay swap
  (guarded by `grep -q c3_compat` / marker checks so they no-op when already
  present). A `/data/pip_packages` directory left by plugin versions for
  openpilot ≤ 0.11.1 (stub modules) is no longer written or read and can be deleted.
- **AGNOS `/tmp` is a 150 MB tmpfs** — pip work is redirected to a root-FS
  TMPDIR to avoid cross-device rename failures and space exhaustion.
- **Boot log.** Each tree-patching section reports what it actually did:
  `[c3_compat] Patched …` only when it wrote the change, otherwise
  `[c3_compat] WARNING …: anchor not found, left untouched`. Sections with several
  replacements name the missing anchors or report `n/m` (§8 applies its found
  pieces independently, §9b only all four or none). The pass ends with
  `Boot patch pass complete`, which claims nothing about the individual sections.
