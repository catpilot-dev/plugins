"""SsdMonitor: SSD state from sysfs/procfs trees (no I/O under /data/media)."""
import os
import sys

import pytest

_PLUGIN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

import ssd_health  # noqa: E402
from ssd_health import SSD_ABSENT, SSD_DOWN, SSD_OK, SsdMonitor  # noqa: E402

MOUNT_RW = "/dev/nvme0n1 /data/media ext4 rw,relatime,discard,errors=remount-ro 0 0\n"  # errors=remount-ro is not "ro"
MOUNT_RO = "/dev/nvme0n1 /data/media ext4 ro,relatime,discard 0 0\n"
OTHER_MOUNTS = "/dev/sda1 / ext4 ro,relatime 0 0\ntmpfs /tmp tmpfs rw 0 0\n"


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t

  def advance(self, dt=2.0):
    self.t += dt


class Tree:
  """A fake root with the three signals and helpers to break them."""

  def __init__(self, tmp_path, mounts=MOUNT_RW, errors="0", block=True):
    self.root = tmp_path
    (tmp_path / "proc").mkdir()
    (tmp_path / "tmp").mkdir()
    self.set_mounts(mounts)
    if errors is not None:
      self.set_errors(errors)
    if block:
      self.add_block()

  def set_mounts(self, mounts):
    (self.root / "proc" / "mounts").write_text(OTHER_MOUNTS + (mounts or ""))

  def set_errors(self, val):
    d = self.root / "sys" / "fs" / "ext4" / "nvme0n1"
    d.mkdir(parents=True, exist_ok=True)
    (d / "errors_count").write_text(f"{val}\n")

  def add_block(self):
    (self.root / "sys" / "block" / "nvme0n1").mkdir(parents=True, exist_ok=True)

  def remove_block(self):
    os.rmdir(self.root / "sys" / "block" / "nvme0n1")

  def monitor(self, clock):
    return SsdMonitor(root=str(self.root), clock=clock)


@pytest.fixture
def clock():
  return Clock()


def test_healthy_is_ok(tmp_path, clock):
  mon = Tree(tmp_path).monitor(clock)
  assert mon.state() == (SSD_OK, "")


def test_ro_without_seen_is_down(tmp_path, clock):
  # fresh monitor started after the dropout: no seen, but the fs is already ro
  t = Tree(tmp_path, mounts=MOUNT_RO, errors="5")
  mon = t.monitor(clock)
  assert mon.state() == (SSD_DOWN, "mounted ro")


def test_block_dev_missing_after_seen_is_down(tmp_path, clock):
  t = Tree(tmp_path)
  mon = t.monitor(clock)
  assert mon.state()[0] == SSD_OK
  t.remove_block()
  clock.advance()
  assert mon.state() == (SSD_DOWN, "nvme0n1 missing")


def test_errors_count_increase_is_down(tmp_path, clock):
  t = Tree(tmp_path)
  mon = t.monitor(clock)
  assert mon.state()[0] == SSD_OK
  t.set_errors(1)
  clock.advance()
  assert mon.state() == (SSD_DOWN, "ext4 errors")


def test_preexisting_errors_not_down(tmp_path, clock):
  t = Tree(tmp_path, errors="3")
  mon = t.monitor(clock)
  assert mon.state() == (SSD_OK, "")
  clock.advance()
  assert mon.state() == (SSD_OK, "")  # still 3: baseline


def test_ro_mount_is_down(tmp_path, clock):
  t = Tree(tmp_path)
  mon = t.monitor(clock)
  assert mon.state()[0] == SSD_OK
  t.set_mounts(MOUNT_RO)
  clock.advance()
  assert mon.state() == (SSD_DOWN, "mounted ro")


def test_unmounted_after_seen_is_down(tmp_path, clock):
  t = Tree(tmp_path)
  mon = t.monitor(clock)
  assert mon.state()[0] == SSD_OK
  t.set_mounts("")
  clock.advance()
  assert mon.state() == (SSD_DOWN, "not mounted")


def test_no_nvme_is_absent(tmp_path, clock):
  t = Tree(tmp_path, mounts="", errors=None, block=False)
  mon = t.monitor(clock)
  assert mon.state() == (SSD_ABSENT, "")
  clock.advance()
  assert mon.state() == (SSD_ABSENT, "")


def test_block_without_rw_mount_never_seen_is_absent(tmp_path, clock):
  # nvme present but never mounted on /data/media rw: not "seen", so not "not mounted"
  t = Tree(tmp_path, mounts="", errors=None)
  assert t.monitor(clock).state() == (SSD_ABSENT, "")


def test_force_flag_is_down(tmp_path, clock):
  t = Tree(tmp_path, mounts="", errors=None, block=False)
  mon = t.monitor(clock)
  assert mon.state()[0] == SSD_ABSENT
  flag = tmp_path / ssd_health.FORCE_DOWN_FLAG.lstrip("/")
  flag.write_text("")
  clock.advance()
  assert mon.state() == (SSD_DOWN, "forced")
  flag.unlink()
  clock.advance()
  assert mon.state()[0] == SSD_ABSENT


def test_force_flag_constant():
  assert ssd_health.FORCE_DOWN_FLAG == "/tmp/c3_ssd_force_down"


def test_cache_ttl(tmp_path, clock):
  t = Tree(tmp_path)
  mon = t.monitor(clock)
  assert mon.state()[0] == SSD_OK
  t.set_mounts(MOUNT_RO)
  clock.advance(0.5)
  assert mon.state()[0] == SSD_OK  # cached
  clock.advance(0.6)
  assert mon.state() == (SSD_DOWN, "mounted ro")


def test_oserror_counts_as_missing(tmp_path, clock):
  t = Tree(tmp_path)
  mon = t.monitor(clock)
  assert mon.state()[0] == SSD_OK
  # /proc/mounts unreadable (a directory) after seen -> mount missing -> down
  (tmp_path / "proc" / "mounts").unlink()
  (tmp_path / "proc" / "mounts").mkdir()
  clock.advance()
  assert mon.state() == (SSD_DOWN, "not mounted")


def test_unparseable_errors_count_is_ignored(tmp_path, clock):
  t = Tree(tmp_path, errors="garbage")
  mon = t.monitor(clock)
  assert mon.state() == (SSD_OK, "")


def test_never_touches_data_media(tmp_path, clock, monkeypatch):
  t = Tree(tmp_path)
  mon = t.monitor(clock)
  real_open = open
  opened = []

  def spy(path, *a, **k):
    opened.append(str(path))
    return real_open(path, *a, **k)
  monkeypatch.setattr("builtins.open", spy)
  mon.state()
  assert opened and not any("/data/media" in p for p in opened)
