#!/usr/bin/env python3
"""Swap the venv's stock raylib comma backend for the one that rotates on the CPU (raylib_cpu_rotate/).

Run by boot_patch.sh on the comma three after venv_sync. Replaces only the exact file from the wheel
catpilot's uv.lock pins; see DESIGN.md. Always exits 0: it never stops the boot.
"""
import argparse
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


def _sha256(data: bytes) -> str:
  return hashlib.sha256(data).hexdigest()


def _pinned(path: Path) -> str:
  return path.read_text().split()[0]


def _sudo(*args: str, check: bool = True) -> bool:
  r = subprocess.run(["sudo", *args], capture_output=True, text=True, timeout=60)
  if r.returncode != 0 and check:
    raise OSError(f"{args[0]}: {r.stderr.strip()[:200]}")
  return r.returncode == 0


def _replace(target: Path, data: bytes, want: str, mode: int):
  """Atomic: copy next to the target, read it back, rename over it. The rootfs is rw only meanwhile."""
  staging = target.with_name(target.name + ".c3_new")
  with tempfile.NamedTemporaryFile(prefix="raylib_", suffix=".so") as tmp:
    tmp.write(data)
    tmp.flush()
    try:
      _sudo("mount", "-o", "remount,rw", "/", check=False)
      _sudo("install", "-m", f"{mode:o}", tmp.name, str(staging))
      if _sha256(staging.read_bytes()) != want:
        raise OSError("the copy does not read back as written")
      _sudo("sync", str(staging))
      _sudo("mv", "-f", str(staging), str(target))
    finally:
      try:
        if staging.exists():
          _sudo("rm", "-f", str(staging), check=False)
      finally:
        if not _sudo("mount", "-o", "remount,ro", "/", check=False):
          log.warning("WARNING: could not remount / read-only")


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
    _replace(target, data, patched, stat.S_IMODE(target.stat().st_mode))
  except Exception as e:  # never stops the boot
    log.warning("WARNING: screen library not installed: %s", e)
    return "failed"
  log.info("Installed the CPU-rotating %s", SO)
  return "replaced"


def main():
  parser = argparse.ArgumentParser(description="Install the CPU-rotating raylib comma backend")
  parser.add_argument("--target", type=Path, default=TARGET)
  parser.add_argument("--assets", type=Path, default=ASSETS)
  args = parser.parse_args()
  logging.basicConfig(level=logging.INFO, format="[raylib_patch] %(message)s")
  patch_raylib(args.target, args.assets)


if __name__ == "__main__":
  main()
