# Comma 3 Compatibility

Keeps the [comma three](https://github.com/commaai/hardware/tree/master/comma_three)
(2021, code name "tici") fully supported on current catpilot, whereas upstream
ended comma three support after v0.10.0, the last stock release that runs on it.

On a comma three device this plugin is **enforced**: it is always on and grayed out in
the Plugins panel, because the device will not run catpilot correctly without it.

## Prerequisite — AGNOS 12.8

The comma three must already be running AGNOS 12.8 before installing catpilot;
on another version the installer refuses, and the setup screen says only "Download
Failed". To get there, either:

+ flash AGNOS 12.8 via https://flash.comma.ai/, or
+ install the latest supported stock openpilot (v0.10.0) via https://openpilot.comma.ai

**After flashing, don't confirm "Update Required".** The flash image starts an older
openpilot that would put the device back on AGNOS 12.6. Reboot, tap the comma logo
at least 6 times and confirm the reset; the setup screen then opens on 12.8.
If you did confirm it, let openpilot install its own update (Settings > Software),
which returns the device to 12.8, and uninstall it afterwards.

**WARNING: flashing wipes all data on the device (drives, settings, pairing).**

**Don't factory reset or uninstall while the device runs catpilot 0.11.1 or 0.11.2.**
Those versions replaced files that AGNOS's own reset and setup screens need, so the
screen may stay black afterwards. Update to v1.0 first (its uninstall puts the files
back), or flash AGNOS 12.8.

Then install catpilot by entering `install.catpilot.dev` under Custom
Software — c3_compat is bundled and applied automatically on every boot, with
no manual setup.

## What it restores

Everything below is applied automatically at every boot:

+ the AGNOS 12.8 Python environment, kept in sync with whichever catpilot
  version is installed. A release brings the packages with it, so nothing is
  downloaded at boot; on other branches an online boot is needed after an update that
  adds packages (without it the boot continues and retries next time)
+ the display, drawn directly on the screen without the Wayland compositor
+ the cellular modem service, which openpilot 1.0 no longer starts on AGNOS 12.8
+ the comma three's panda (STM32F4) over USB, including its health reporting
+ the road and cabin cameras (AR0231 sensor) and video recording

## SSD and recording status

The comma three stores drives on an NVMe SSD (`/data/media`). Its PCIe link
sometimes drops, most often a short while after a cold start. When that happens
the drive's filesystem aborts and `loggerd` dies. Recovering the SSD needs a
**reboot**: the kernel will not re-attach the device without one.

+ **Red SSD icon** (onroad, at the top right) or a **red banner across the top** (parked): "SSD lost - reboot to
  recover". Nothing is being recorded until you reboot.
+ **Grey icon** "Not recording" (onroad): the SSD is fine but a recording
  process (`loggerd`, `encoderd`, `deleter` or `uploader`) has stopped.
+ Tap the red icon or banner to reboot: it asks "SSD lost. Reboot the C3 now?"
  and reboots only on Reboot. Unlike Settings, this also works while engaged, and
  a reboot at speed drops engagement for about 40 s.
+ Neither shows when all is well. The red icon and banner never show on a comma
  three without an SSD.

Both are silent: no sound, no flashing.

A logging failure no longer blocks or ends engagement. If only recording
processes are down, openpilot stays engageable and an engaged drive is not
disabled. If any process that drives the car is down (for example `modeld`,
`camerad` or `controlsd`), even together with `loggerd`, openpilot behaves as
upstream: no engagement, and an engaged drive soft-disables.

## First boot after an update

Upstream openpilot no longer carries the comma three's camera sensor and panda
USB code, so catpilot builds that support on the device. The first
boot after installing or updating takes noticeably longer than usual while
it builds and syncs the Python environment. Keep the device powered until the
home screen appears; later boots are normal.

Please
[report any issues](https://github.com/catpilot-dev/plugins/issues). Use at your
own risk — we are not liable for any consequences.

## More

Every compatibility shim, why it exists, and how it hooks in at boot are in
[DESIGN.md](DESIGN.md).
