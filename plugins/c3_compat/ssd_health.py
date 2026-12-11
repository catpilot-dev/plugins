"""SSD state for the C3's NVMe (/data/media), from sysfs/procfs only.

Passive on purpose: it never touches a file under /data/media (a read on a dead
filesystem can hang in D state) and never reads PCI config space. The signals are

  /sys/fs/ext4/nvme0n1/errors_count   rises when ext4 aborts
  /sys/block/nvme0n1                  the block device exists
  /proc/mounts                        /dev/nvme0n1 on /data/media, rw or ro

The UI process and plugind each hold their own SsdMonitor; no IPC is needed.
Only the standard library is imported, so every process can load this module.
"""
import os
import time

SSD_OK = "ok"
SSD_DOWN = "down"
SSD_ABSENT = "absent"

# On-device test switch: while this file exists the state is down ("forced").
# /tmp is cleared by a reboot. Honoured by the UI and plugind only (the
# recording filter never looks at the SSD state).
FORCE_DOWN_FLAG = "/tmp/c3_ssd_force_down"

_ERRORS_COUNT = "sys/fs/ext4/nvme0n1/errors_count"
_BLOCK_DEV = "sys/block/nvme0n1"
_MOUNTS = "proc/mounts"
_NVME_DEV = "/dev/nvme0n1"
_MEDIA = "/data/media"


class SsdMonitor:
  def __init__(self, root: str = "/", ttl: float = 1.0, clock=time.monotonic):
    self._root = root
    self._ttl = ttl
    self._clock = clock
    self._cached: tuple[str, str] = (SSD_ABSENT, "")
    self._cached_at: float | None = None
    self._seen = False             # latched: block device present AND rw nvme mount on /data/media
    self._baseline: int | None = None   # errors_count at the first successful read

  def _path(self, rel: str) -> str:
    return os.path.join(self._root, rel.lstrip("/"))

  def _errors_count(self) -> int | None:
    try:
      with open(self._path(_ERRORS_COUNT)) as f:
        return int(f.read().strip())
    except (OSError, ValueError):
      return None

  def _nvme_mount_opts(self) -> list[str] | None:
    """Mount options of /dev/nvme0n1 on /data/media (the last such line wins), or None."""
    try:
      with open(self._path(_MOUNTS)) as f:
        lines = f.read().splitlines()
    except OSError:
      return None
    opts = None
    for line in lines:
      parts = line.split()
      if len(parts) >= 4 and parts[0] == _NVME_DEV and parts[1] == _MEDIA:
        opts = parts[3].split(",")
      elif len(parts) >= 2 and parts[1] == _MEDIA:
        opts = None   # something else was mounted over it later
    return opts

  def _compute(self) -> tuple[str, str]:
    forced = os.path.exists(self._path(FORCE_DOWN_FLAG))
    errors = self._errors_count()
    if errors is not None and self._baseline is None:
      self._baseline = errors
    block = os.path.exists(self._path(_BLOCK_DEV))
    opts = self._nvme_mount_opts()
    mounted = opts is not None
    ro = mounted and "ro" in opts
    if block and mounted and not ro:
      self._seen = True

    if forced:
      return SSD_DOWN, "forced"
    if ro:
      return SSD_DOWN, "mounted ro"
    if self._seen and not block:
      return SSD_DOWN, "nvme0n1 missing"
    if errors is not None and self._baseline is not None and errors > self._baseline:
      return SSD_DOWN, "ext4 errors"
    if self._seen and not mounted:
      return SSD_DOWN, "not mounted"
    if not self._seen:
      return SSD_ABSENT, ""
    return SSD_OK, ""

  def state(self) -> tuple[str, str]:
    """(state, reason), cached for ttl seconds."""
    now = self._clock()
    if self._cached_at is not None and now - self._cached_at < self._ttl:
      return self._cached
    self._cached = self._compute()
    self._cached_at = now
    return self._cached
