#!/usr/bin/env python3
"""The comma three's raylib files in the venv; see DESIGN.md. Always exits 0: it stops neither boot nor uninstall.

Default, run by boot_patch.sh after venv_sync: swap the backend of the wheel catpilot's uv.lock pins for the
one that rotates on the CPU (raylib_cpu_rotate/).
--restore-stock, run by stock_weston.sh at uninstall: put back AGNOS's own raylib/pyray .py files (raylib_stock/).
"""
import argparse
import contextlib
import hashlib
import logging
import lzma
import os
import stat
import subprocess
import tempfile
from pathlib import Path

log = logging.getLogger("raylib_patch")

SO = "_raylib_comma.abi3.so"
TARGET = Path("/usr/local/venv/lib/python3.12/site-packages/raylib_nb") / SO
ASSETS = Path(__file__).resolve().parent / "raylib_cpu_rotate"
SITE = Path("/usr/local/venv/lib/python3.12/site-packages")
STOCK = Path(__file__).resolve().parent / "raylib_stock"


def _sha256(data: bytes) -> str:
  return hashlib.sha256(data).hexdigest()


def _pinned(path: Path) -> str:
  return path.read_text().split()[0]


def _sudo(*args: str, check: bool = True) -> bool:
  r = subprocess.run(["sudo", *args], capture_output=True, text=True, timeout=60)
  if r.returncode != 0 and check:
    raise OSError(f"{args[0]}: {r.stderr.strip()[:200]}")
  return r.returncode == 0


@contextlib.contextmanager
def _writable_root():
  try:
    _sudo("mount", "-o", "remount,rw", "/", check=False)
    yield
  finally:
    if not _sudo("mount", "-o", "remount,ro", "/", check=False):
      log.warning("WARNING: could not remount / read-only")


def _replace(target: Path, data: bytes, want: str, mode: int):
  """Atomic: copy next to the target, read it back, rename over it. Needs the rootfs writable."""
  staging = target.with_name(target.name + ".c3_new")
  with tempfile.NamedTemporaryFile(prefix="raylib_") as tmp:
    tmp.write(data)
    tmp.flush()
    try:
      _sudo("install", "-D", "-m", f"{mode:o}", tmp.name, str(staging))
      if _sha256(staging.read_bytes()) != want:
        raise OSError("the copy does not read back as written")
      _sudo("sync", str(staging))
      _sudo("mv", "-f", str(staging), str(target))
    finally:
      if staging.exists():
        _sudo("rm", "-f", str(staging), check=False)


def patch_raylib(target: Path = TARGET, assets: Path = ASSETS) -> str:
  """'current' | 'replaced' | 'missing' | 'unknown' | 'failed'; all but the first two log one warning."""
  try:
    if not target.is_file():
      log.warning("WARNING: %s not found, screen library not installed", target)
      return "missing"
    patched = _pinned(assets / f"{SO}.sha256")
    have = _sha256(target.read_bytes())
    if have == patched:
      return "current"
    if have != _pinned(assets / f"{SO}.orig.sha256"):
      log.warning("WARNING: %s is not the pinned wheel's library (sha256 %s), left untouched", target, have)
      return "unknown"
    data = lzma.decompress((assets / f"{SO}.xz").read_bytes())
    if _sha256(data) != patched:
      raise OSError(f"{SO}.xz does not match its sha256")
    mode = stat.S_IMODE(target.stat().st_mode)
    with _writable_root():
      _replace(target, data, patched, mode)
  except Exception as e:  # never stops the boot
    log.warning("WARNING: screen library not installed: %s", e)
    return "failed"
  log.info("Installed the CPU-rotating %s", SO)
  return "replaced"


def restore_stock(site: Path = SITE, assets: Path = STOCK) -> str:
  """'current' | 'restored' | 'no-library' | 'failed'; the last two log one warning."""
  try:
    want_so, so = (assets / "stock_so.sha256").read_text().split()
    if not (site / so).is_file() or _sha256((site / so).read_bytes()) != want_so:
      log.warning("WARNING: the stock %s is not in the venv, so AGNOS's setup and reset screens cannot be restored; "
                  "flash AGNOS 12.8 to get them back", so)
      return "no-library"
    pending = []  # every asset is checked before the first file is written
    for line in (assets / "SHA256SUMS").read_text().splitlines():
      want, rel = line.split()
      target = site / rel
      if target.is_file() and _sha256(target.read_bytes()) == want:
        continue
      data = lzma.decompress((assets / f"{rel}.xz").read_bytes())
      if _sha256(data) != want:
        raise OSError(f"{rel}.xz does not match its sha256")
      pending.append((target, data, want))
    if not pending:
      return "current"
    with _writable_root():
      for target, data, want in pending:
        _replace(target, data, want, 0o644)
        for pyc in target.parent.glob(f"__pycache__/{target.stem}.*.pyc"):
          _sudo("rm", "-f", str(pyc), check=False)
  except Exception as e:  # never blocks the uninstall
    log.warning("WARNING: stock screen files not restored: %s", e)
    return "failed"
  log.info("Restored %d stock raylib files", len(pending))
  return "restored"


def main():
  parser = argparse.ArgumentParser(description="Install the CPU-rotating raylib comma backend, or restore AGNOS's files")
  parser.add_argument("--target", type=Path, default=TARGET)
  parser.add_argument("--assets", type=Path, default=ASSETS)
  parser.add_argument("--restore-stock", action="store_true", help="put AGNOS's raylib/pyray .py files back")
  parser.add_argument("--site", type=Path, default=SITE)
  parser.add_argument("--stock-assets", type=Path, default=STOCK)
  args = parser.parse_args()
  logging.basicConfig(level=logging.INFO, format="[raylib_patch] %(message)s")
  if args.restore_stock:
    restore_stock(args.site, args.stock_assets)
  else:
    patch_raylib(args.target, args.assets)


if __name__ == "__main__":
  main()
