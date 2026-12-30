#!/usr/bin/env python3
"""venv_sync: ensure C3 venv matches the deployed branch's uv.lock.

Primary mode (--ensure, default):
  Parse /data/openpilot/uv.lock, check each package against what's installed
  in the AGNOS 12.8 venv, install anything missing or at the wrong version.
  Runs at boot in boot_patch.sh BEFORE openpilot launches — guarantees the
  venv is correct regardless of how the code got deployed.

Fast path:
  Caches the hash of the last successfully synced uv.lock together with a
  fingerprint of the venv (site-packages mtime). If both still match, skip
  entirely (<100ms on normal boots).

Usage:
  python venv_sync.py                     # ensure venv matches local uv.lock
  python venv_sync.py --check-only        # report status, don't install
  python venv_sync.py --dry-run           # show what would be installed
  python venv_sync.py --json              # JSON output for programmatic use
  python venv_sync.py --list-wheels --lock uv.lock    # JSON: the wheels a C3 needs (release builder)
  python venv_sync.py --payload-wheel pyzmq==27.2.0   # path of a payload wheel matching the lock, or nothing

A wheel in payload/wheels next to uv.lock is used instead of the network when its sha256 is the lock's.

Designed for C3 with Python 3.12 (AGNOS 12.8 venv).
Uses only stdlib — no extra dependencies required.
"""
import argparse
import hashlib
import json
import logging
import os
import re
import subprocess
import sys
import tomllib
from pathlib import Path
from urllib.parse import unquote

log = logging.getLogger("venv_sync")

# The shared `config` module lives one directory up (/data/plugins-runtime/ on the
# device, plugins/ in the repo). boot_patch.sh runs this file as a bare script before
# launch_chffrplus.sh exports PYTHONPATH, so the import path is set here.
_RUNTIME_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _RUNTIME_ROOT not in sys.path:
    sys.path.insert(0, _RUNTIME_ROOT)
from config import OPENPILOT_DIR, plugin_data_dir  # noqa: E402

# --- Paths ---
LOCAL_LOCK = os.path.join(OPENPILOT_DIR, "uv.lock")
VENV_SITE = "/usr/local/venv/lib/python3.12/site-packages"
VENV_PIP = "/usr/local/venv/bin/pip"
VENV_PYTHON = "/usr/local/venv/bin/python3"
# In the plugin's data/ dir: install.sh replaces the rest of the runtime dir on every boot
HASH_CACHE = str(plugin_data_dir("c3_compat") / ".venv_synced_hash")

# --- C3 target platform ---
TARGET_PYTHON = "cp312"
TARGET_ARCH = "aarch64"

# commaai/dependencies wheels (native libs SConstruct imports) — always synced, even from optional groups
NATIVE_DEPS_PREFIX = "comma-deps-"

# The lock entry for openpilot itself (editable '.'): the root of the dependency walk
ROOT_PACKAGE = "openpilot"

# openpilot's optional group of its submodules (workspace packages: no wheel, built or imported from the
# tree). v1.0 is recognised by msgq-ipc in it: there a runtime-only walk follows the whole group, and
# msgq-ipc's `build` extra (nanobind, scons). 0.11.2 has the group too and keeps its released selection.
SUBMODULES_GROUP = "submodules"
BUILD_INPUT_PACKAGES = {"msgq-ipc"}
BUILD_EXTRA = "build"

# pip install of one wheel on the C3: numpy took > 120 s on UFS (0.11.2 upgrade)
PIP_INSTALL_TIMEOUT_S = 600

# --- Packages pinned by boot_patch.sh — do not override ---
# pycapnp: 2.2.2 has 6MB/s memory leak in Event.new_message() on C3;
#          boot_patch.sh downgrades to 2.1.0 before venv_sync runs.
SKIP_PACKAGES = {"pycapnp"}
PYCAPNP_VERSION = "2.1.0"  # what boot_patch.sh installs


def sha256_of(text: str) -> str:
    return hashlib.sha256(text.encode()).hexdigest()


def _venv_fingerprint() -> str:
    """Fingerprint of the venv's installed state: the site-packages directory mtime.

    pip adding/removing a package or dist-info dir changes it, and an AGNOS reflash
    (which resets the venv but not /data) puts back the image's value. "" if it
    can't be stat'ed — then the fast path is never taken.
    """
    try:
        return str(os.stat(VENV_SITE).st_mtime_ns)
    except OSError:
        return ""


def _read_cached_state() -> tuple[str, str]:
    """(lock hash, venv fingerprint) of the last successful sync; ("", "") if none.

    A file in the old one-field format (hash only) counts as no cache.
    """
    try:
        with open(HASH_CACHE) as f:
            fields = f.read().split()
    except OSError:
        return "", ""
    if len(fields) != 2:
        return "", ""
    return fields[0], fields[1]


def _write_cached_state(lock_hash: str):
    """Record a successful sync. Call after all installs: the fingerprint is read now."""
    fingerprint = _venv_fingerprint()
    if not fingerprint:
        log.warning("Could not stat %s, not caching the sync", VENV_SITE)
        return
    try:
        os.makedirs(os.path.dirname(HASH_CACHE), exist_ok=True)
        with open(HASH_CACHE, "w") as f:
            f.write(f"{lock_hash} {fingerprint}\n")
    except OSError as e:
        log.warning("Could not write hash cache: %s", e)


class PackageInfo:
    __slots__ = ("name", "version", "wheel_url", "wheel_hash")

    def __init__(self, name: str, version: str, wheel_url: str = "", wheel_hash: str = ""):
        self.name = name
        self.version = version
        self.wheel_url = wheel_url
        self.wheel_hash = wheel_hash

    def __repr__(self):
        return f"PackageInfo({self.name}=={self.version})"


def _wheel_matches_target(url: str) -> bool:
    """Check if a wheel URL is compatible with C3 (cp312 + aarch64 + linux, or py3-none-any)."""
    filename = url.rsplit("/", 1)[-1]

    # AGNOS is glibc: a musl wheel carries "aarch64" and "linux" too but cannot be imported
    if "musllinux" in filename:
        return False

    # Pure-python wheels work everywhere
    if "py3-none-any" in filename or "py2.py3-none-any" in filename:
        return True

    # Python-agnostic native wheels for this platform (openpilot 0.11.2's
    # comma-deps-* bundles: py3-none-manylinux_2_28_aarch64; AGNOS 12.8 is glibc 2.39)
    if "py3-none-" in filename and TARGET_ARCH in filename and "linux" in filename:
        return True

    # ABI-compatible wheels (e.g., cp39-abi3-manylinux*aarch64)
    if TARGET_ARCH in filename and "linux" in filename:
        if TARGET_PYTHON in filename:
            return True
        if "abi3" in filename:
            m = re.search(r"cp3(\d+)-abi3", filename)
            if m and int(m.group(1)) <= 12:
                return True

    return False


def _eval_single_marker(clause: str) -> bool | None:
    """Evaluate a single marker clause for C3 (Python 3.12, aarch64, linux).

    Returns True/False if deterministic, None if unknown.
    """
    clause = clause.strip()

    # C3 environment values:
    #   sys_platform = 'linux'
    #   platform_machine = 'aarch64'
    #   os_name = 'posix'
    #   platform_python_implementation = 'CPython'
    #   implementation_name = 'cpython'
    #   python_full_version = '3.12.x'

    # == checks (equality)
    if "sys_platform == 'darwin'" in clause:
        return False
    if "sys_platform == 'win32'" in clause:
        return False
    if "os_name == 'nt'" in clause:
        return False
    if "implementation_name == 'pypy'" in clause:
        return False

    if "sys_platform == 'linux'" in clause:
        return True
    if "platform_machine == 'aarch64'" in clause:
        return True
    if "os_name == 'posix'" in clause:
        return True
    if "platform_python_implementation == 'CPython'" in clause:
        return True
    if "platform_python_implementation != 'PyPy'" in clause:
        return True

    # != checks (inequality)
    if "sys_platform != 'linux'" in clause:
        return False
    if "sys_platform != 'darwin'" in clause:
        return True
    if "sys_platform != 'win32'" in clause:
        return True
    if "platform_machine != 'aarch64'" in clause:
        return False

    # Python version checks (we're on 3.12)
    if "python_full_version < '3.12'" in clause:
        return False
    if "python_version < '3'" in clause or "python_version < '2'" in clause:
        return False

    return None  # unknown


def _marker_applies_to_c3(marker: str) -> bool:
    """Evaluate a PEP 508 environment marker for C3 (Python 3.12, aarch64, linux).

    Returns True if the marker condition is satisfied on C3.
    Handles compound `and`/`or` expressions from uv.lock.
    Defaults to True for unknown markers (safe: install rather than miss).
    """
    if not marker:
        return True

    marker = marker.strip()

    # Handle compound OR: all clauses must be False for the whole thing to be False
    if " or " in marker:
        clauses = marker.split(" or ")
        results = [_eval_single_marker(c) for c in clauses]
        # If any clause is True, the OR is True
        if any(r is True for r in results):
            return True
        # If all clauses are deterministically False, the OR is False
        if all(r is False for r in results):
            return False
        # Some unknown — default True (safe)
        return True

    # Handle compound AND: any clause being False makes the whole thing False
    if " and " in marker:
        clauses = marker.split(" and ")
        results = [_eval_single_marker(c) for c in clauses]
        # If any clause is False, the AND is False
        if any(r is False for r in results):
            return False
        # If all clauses are deterministically True, the AND is True
        if all(r is True for r in results):
            return True
        # Some unknown — default True (safe)
        return True

    # Single clause
    result = _eval_single_marker(marker)
    return result if result is not None else True


def _pick_wheel(pkg: dict) -> tuple[str, str]:
    """(url, sha256) of the lock entry's first wheel the C3 can use; ("", "") if none."""
    for w in pkg.get("wheels", []):
        url = w.get("url", "")
        if _wheel_matches_target(url):
            raw_hash = w.get("hash", "")
            return url, raw_hash[7:] if raw_hash.startswith("sha256:") else ""
    return "", ""


def lock_wheel(lock_text: str, name: str, version: str) -> tuple[str, str]:
    """(url, sha256) the lock pins for the C3's name==version; ("", "") if it pins none."""
    for pkg in tomllib.loads(lock_text).get("package", []):
        if pkg.get("name") == name and pkg.get("version") == version:
            return _pick_wheel(pkg)
    return "", ""


def list_wheels(lock_text: str) -> list[dict]:
    """The wheels a release payload needs for a C3: what the boot sync may install, plus pycapnp.

    Raises rather than return a list a device could not complete its venv from.
    """
    wheels = {n: (p.version, p.wheel_url, p.wheel_hash)
              for n, p in parse_lock_packages(lock_text, runtime_only=True).items()
              if p.wheel_url and n not in SKIP_PACKAGES}
    wheels["pycapnp"] = (PYCAPNP_VERSION, *lock_wheel(lock_text, "pycapnp", PYCAPNP_VERSION))
    bad = sorted(n for n, (_, url, sha) in wheels.items() if not (url and sha))
    if bad:
        raise ValueError(f"uv.lock pins no hashed C3 wheel for: {', '.join(bad)} (pycapnp must be {PYCAPNP_VERSION})")
    return [{"name": n, "version": v, "url": url, "sha256": sha} for n, (v, url, sha) in sorted(wheels.items())]


def payload_dir(lock_path: str) -> str:
    """A release checkout ships its wheels next to uv.lock."""
    return os.path.join(os.path.dirname(os.path.abspath(lock_path)), "payload", "wheels")


def wheel_filename(url: str) -> str:
    return unquote(url.rsplit("/", 1)[-1])


def payload_wheel(directory: str, url: str, sha256: str) -> str:
    """The payload's copy of the wheel at url, if its sha256 is the lock's; else ""."""
    if not sha256:
        return ""
    path = os.path.join(directory, wheel_filename(url))
    try:
        with open(path, "rb") as f:
            digest = hashlib.file_digest(f, "sha256").hexdigest()
    except OSError:
        return ""
    if digest != sha256:
        log.warning("%s does not match uv.lock, using the network", path)
        return ""
    return path


def parse_lock_packages(lock_text: str, runtime_only: bool = False) -> dict[str, PackageInfo]:
    """Parse uv.lock TOML → {name: PackageInfo}.

    Resolves the dependency graph to determine which packages are actually
    needed on C3 (linux/aarch64), filtering out macOS-only, Windows-only, and
    other platform-specific packages.

    If runtime_only=True, skip optional-dependencies (dev/testing/docs/tools)
    and only include packages needed to build and run openpilot.
    """
    data = tomllib.loads(lock_text)

    # Build full package index
    all_packages = {}
    for pkg in data.get("package", []):
        name = pkg.get("name", "")
        version = pkg.get("version", "")
        if not name or not version:
            continue

        wheel_url, wheel_hash = _pick_wheel(pkg)

        # uv.lock uses "optional-dependencies" (not "dev-dependencies") for dev/test/tools groups
        opt_deps = pkg.get("optional-dependencies", {})

        all_packages[name] = {
            "info": PackageInfo(name, version, wheel_url, wheel_hash),
            "deps": pkg.get("dependencies", []),
            "opt_deps": opt_deps,
        }

    # Walk dependency graph from root, filtering by platform markers
    needed = set()
    _walk_deps(all_packages, needed, include_optional=not runtime_only)

    mode = "runtime-only" if runtime_only else "full"
    log.debug("Dependency walk (%s): %d/%d packages needed on C3", mode, len(needed), len(all_packages))
    return {name: all_packages[name]["info"] for name in needed if name in all_packages}


def _walk_deps(packages: dict, needed: set, root: str | None = None,
               include_optional: bool = True):
    """Walk the dependency graph, collecting packages reachable via C3-compatible markers.

    If include_optional=False, skip optional-dependencies (dev/testing/docs/tools)
    except comma-deps-* and, on v1.0, the submodules group.
    """
    # Find root package. openpilot's own lock entry is named 'openpilot'; the older heuristic
    # (first package with optional-dependencies) picks msgq-ipc on a v1.0 lock, which sorts
    # before it and also has a `build` extra, and the walk then covers one package.
    if root is None and ROOT_PACKAGE in packages:
        root = ROOT_PACKAGE
    if root is None:
        for candidate in packages:
            if packages[candidate].get("opt_deps"):
                root = candidate
                break
        if root is None:
            # No clear root — include everything
            needed.update(packages.keys())
            return

    queue = [root]
    while queue:
        name = queue.pop()
        if name in needed or name not in packages:
            continue
        needed.add(name)

        pkg = packages[name]
        # Regular dependencies (with marker filtering at every edge)
        for dep in pkg["deps"]:
            dep_name = dep["name"]
            marker = dep.get("marker", "")
            if _marker_applies_to_c3(marker) and dep_name not in needed:
                queue.append(dep_name)

        # Optional dependencies (dev/testing/tools groups — only from root package).
        # The vendored native libraries (comma-deps-*) are build inputs: SConstruct
        # imports every one it links (c3_compat adds libusb for pandad USB) and some
        # sit only in optional groups upstream, so a runtime-only walk keeps them.
        if name == root:
            for group, group_deps in pkg["opt_deps"].items():
                v10_submodules = group == SUBMODULES_GROUP and any(d["name"] in BUILD_INPUT_PACKAGES for d in group_deps)
                for dep in group_deps:
                    dep_name = dep["name"]
                    marker = dep.get("marker", "")
                    if not (include_optional or v10_submodules or dep_name.startswith(NATIVE_DEPS_PREFIX)):
                        continue
                    if _marker_applies_to_c3(marker) and dep_name not in needed:
                        queue.append(dep_name)
        elif name in BUILD_INPUT_PACKAGES:
            for dep in pkg["opt_deps"].get(BUILD_EXTRA, []):
                dep_name = dep["name"]
                if _marker_applies_to_c3(dep.get("marker", "")) and dep_name not in needed:
                    queue.append(dep_name)


class PackageAction:
    __slots__ = ("name", "installed_version", "needed_version", "wheel_url", "wheel_hash", "action")

    def __init__(self, name, installed_version, needed_version, wheel_url, wheel_hash, action):
        self.name = name
        self.installed_version = installed_version
        self.needed_version = needed_version
        self.wheel_url = wheel_url
        self.wheel_hash = wheel_hash
        self.action = action  # "install" or "upgrade"

    def __repr__(self):
        if self.action == "upgrade":
            return f"{self.name}: {self.installed_version} → {self.needed_version}"
        return f"{self.name}: (new) {self.needed_version}"


def _batch_get_installed_versions(names: list[str]) -> dict[str, str | None]:
    """Get installed versions of all packages in a single subprocess.

    Returns {name: version_string} for installed packages,
    {name: None} for missing packages.
    """
    if not names:
        return {}

    # Build a Python script that checks all packages at once
    check_script = "from importlib.metadata import version\n"
    check_script += "names = %r\n" % names
    check_script += """for n in names:
    try:
        print(f"{n}={version(n)}")
    except Exception:
        print(f"{n}=__MISSING__")
"""

    python_bin = VENV_PYTHON if os.path.exists(VENV_PYTHON) else sys.executable
    try:
        result = subprocess.run(
            [python_bin, "-c", check_script],
            capture_output=True, text=True, timeout=30)
        versions = {}
        for line in result.stdout.strip().split("\n"):
            if "=" in line:
                name, ver = line.split("=", 1)
                versions[name] = None if ver == "__MISSING__" else ver
        return versions
    except Exception as e:
        log.warning("Batch version check failed: %s", e)
        return {n: None for n in names}


def find_actions(packages: dict[str, PackageInfo]) -> list[PackageAction]:
    """Compare packages from uv.lock against what's installed in the venv.

    Returns list of packages that need to be installed or upgraded.
    Only considers packages that have compatible wheels for C3.
    """
    # Filter to packages with installable wheels, excluding boot_patch-pinned packages
    installable = {n: p for n, p in packages.items() if p.wheel_url and n not in SKIP_PACKAGES}
    if not installable:
        return []

    log.info("Checking %d packages with aarch64 wheels against installed venv...", len(installable))

    # Batch check all installed versions (single subprocess, ~1 second)
    installed = _batch_get_installed_versions(list(installable.keys()))

    actions = []
    for name, pkg in installable.items():
        current = installed.get(name)
        if current is None:
            actions.append(PackageAction(
                name, "", pkg.version, pkg.wheel_url, pkg.wheel_hash, "install"))
        elif current != pkg.version:
            actions.append(PackageAction(
                name, current, pkg.version, pkg.wheel_url, pkg.wheel_hash, "upgrade"))

    return actions


def _pip_spec(act: PackageAction) -> str:
    """The wheel URL pip installs; with the lock's sha256 as a #sha256= fragment pip verifies it."""
    if act.wheel_hash:
        return f"{act.wheel_url}#sha256={act.wheel_hash}"
    return act.wheel_url


# pip's stderr when the network is the problem (offline boot, DNS down, captive portal): one such
# failure means every further download would fail the same way, after the same retries.
NETWORK_ERROR_MARKERS = (
    "failed to establish a new connection", "temporary failure in name resolution",
    "name or service not known", "network is unreachable", "no route to host",
    "max retries exceeded", "connection refused", "connection reset", "connection broken",
    "timed out", "connectionerror", "proxyerror", "ssl: ", "sslerror",
)

# per download: pip's own socket timeout and retry count (its defaults are 15 s and 5 retries,
# minutes per package when offline); a slow link still gets PIP_INSTALL_TIMEOUT_S overall
PIP_NETWORK_ARGS = ("--timeout", "15", "--retries", "1")


def is_network_error(stderr: str) -> bool:
    low = (stderr or "").lower()
    return any(m in low for m in NETWORK_ERROR_MARKERS)


def install_packages(actions: list[PackageAction], dry_run: bool = False, wheel_dir: str = "") -> dict:
    """Install packages into the AGNOS 12.8 venv.

    Remounts root rw, pip installs wheels, remounts ro (always, also on an unexpected error).
    Wheels matching in wheel_dir (the release payload) come from there. After the first network
    failure nothing more is downloaded: payload wheels still install, the rest is reported as
    skipped (offline: true) and the next boot tries again; nothing here blocks the boot for long.
    Returns summary dict.
    """
    if not actions:
        return {"installed": [], "failed": [], "skipped": []}

    installed = []
    failed = []
    skipped = []
    offline = False

    if dry_run:
        for act in actions:
            log.info("  [dry-run] Would %s %s==%s from %s",
                     act.action, act.name, act.needed_version, act.wheel_url)
            installed.append({"name": act.name, "version": act.needed_version, "action": act.action})
        return {"installed": installed, "failed": failed, "skipped": [], "dry_run": True}

    # Remount root read-write
    log.info("Remounting / read-write for venv patching")
    subprocess.run(["sudo", "mount", "-o", "remount,rw", "/"],
                   capture_output=True, timeout=10)

    # Use a tmpdir on the same filesystem as the venv to avoid cross-device link errors
    # (AGNOS /tmp is a 150MB tmpfs — pip can't os.rename() from tmpfs to root ext4)
    pip_tmpdir = "/usr/local/tmp/pip"
    try:
        subprocess.run(["sudo", "mkdir", "-p", pip_tmpdir], capture_output=True, timeout=5)

        # pip_env: set TMPDIR on the root filesystem, keep PATH for pip to find itself
        pip_env = {**os.environ, "TMPDIR": pip_tmpdir}

        for act in actions:
            local = payload_wheel(wheel_dir, act.wheel_url, act.wheel_hash) if wheel_dir else ""
            if offline and not local:
                skipped.append({"name": act.name, "version": act.needed_version, "reason": "offline"})
                continue
            log.info("  Installing %s==%s (%s%s)", act.name, act.needed_version, act.action,
                     ", from the payload" if local else "")
            try:
                # sudo required: venv is root-owned on read-only root filesystem
                # No --target: install into venv normally so dist-info gets updated correctly
                source = ("--no-index", "-q", f"{Path(local).as_uri()}#sha256={act.wheel_hash}") if local \
                    else (*PIP_NETWORK_ARGS, "-q", _pip_spec(act))
                cmd = ["sudo", "-E", VENV_PIP, "install", "--disable-pip-version-check",
                       "--no-deps", "--no-cache-dir", *source]
                result = subprocess.run(cmd, capture_output=True, text=True, timeout=PIP_INSTALL_TIMEOUT_S,
                                        env=pip_env)
                if result.returncode == 0:
                    installed.append({"name": act.name, "version": act.needed_version, "action": act.action})
                    log.info("    OK")
                else:
                    failed.append({"name": act.name, "version": act.needed_version,
                                   "error": result.stderr.strip()[:200]})
                    log.error("    FAILED: %s", result.stderr.strip()[:200])
                    if not local and is_network_error(result.stderr):
                        offline = True
            except subprocess.TimeoutExpired:
                failed.append({"name": act.name, "version": act.needed_version, "error": "timeout"})
                log.error("    FAILED: timeout")
            except Exception as e:
                failed.append({"name": act.name, "version": act.needed_version, "error": str(e)})
                log.error("    FAILED: %s", e)
        if offline:
            log.error("Network unreachable: %d package(s) not installed (%d not even tried). "
                      "Boot continues; the next boot retries.", len(failed) + len(skipped), len(skipped))
    finally:
        # Clean up pip tmpdir, then re-seal the root filesystem whatever happened above
        subprocess.run(["sudo", "rm", "-rf", pip_tmpdir], capture_output=True, timeout=10)
        log.info("Remounting / read-only")
        subprocess.run(["sudo", "mount", "-o", "remount,ro", "/"],
                       capture_output=True, timeout=10)

    result = {"installed": installed, "failed": failed, "skipped": skipped}
    if offline:
        result["offline"] = True
    return result


def ensure_venv(check_only: bool = False, dry_run: bool = False,
                lock_path: str | None = None, runtime_only: bool = False) -> dict:
    """Ensure the venv matches the local uv.lock. Primary entry point.

    1. Read /data/openpilot/uv.lock (or override with lock_path)
    2. Fast path: if the lock hash and the venv fingerprint both match the
       cached .venv_synced_hash, skip
    3. Parse packages, batch-check installed versions
    4. Install missing/wrong-version packages
    5. Cache lock hash + venv fingerprint on success

    Returns: {synced: bool, actions: [...], installed: [...], ...}
    """
    # Read local lock
    path = lock_path or LOCAL_LOCK
    try:
        with open(path) as f:
            lock_text = f.read()
    except FileNotFoundError:
        log.warning("uv.lock not found at %s", path)
        return {"synced": False, "error": f"uv.lock not found at {path}"}

    lock_hash = sha256_of(lock_text)

    # Fast path: already synced for this exact uv.lock, and the venv is unchanged since
    cached_hash, cached_fingerprint = _read_cached_state()
    fingerprint = _venv_fingerprint()
    if (fingerprint and cached_hash == lock_hash and cached_fingerprint == fingerprint
            and not check_only and not dry_run):
        log.info("venv already synced for uv.lock %s (cached)", lock_hash[:12])
        return {"synced": True, "cached": True, "hash": lock_hash[:12]}

    # Parse packages
    packages = parse_lock_packages(lock_text, runtime_only=runtime_only)
    log.info("Parsed %d packages from uv.lock (%s)", len(packages), lock_hash[:12])

    # Compare against installed venv
    actions = find_actions(packages)

    if not actions:
        log.info("venv is in sync — all %d installable packages match", len(packages))
        if not check_only and not dry_run:
            _write_cached_state(lock_hash)
        return {"synced": True, "cached": False, "hash": lock_hash[:12],
                "checked": len(packages)}

    log.info("Found %d package(s) to %s:", len(actions),
             "check" if check_only else ("install" if not dry_run else "dry-run"))
    for act in actions:
        log.info("  %s", act)

    if check_only:
        return {
            "synced": False, "hash": lock_hash[:12],
            "actions": [{"name": a.name, "installed": a.installed_version,
                         "needed": a.needed_version, "action": a.action} for a in actions],
        }

    # Install
    result = install_packages(actions, dry_run=dry_run, wheel_dir=payload_dir(path))

    synced = len(result["failed"]) == 0
    if synced and not dry_run:
        _write_cached_state(lock_hash)

    return {"synced": synced, "hash": lock_hash[:12], **result}


def main():
    parser = argparse.ArgumentParser(
        description="Ensure C3 venv matches deployed branch's uv.lock")
    parser.add_argument("--lock", default=None,
                        help="Path to uv.lock (default: /data/openpilot/uv.lock)")
    parser.add_argument("--check-only", action="store_true",
                        help="Report status without installing (exit 0=synced, 1=not)")
    parser.add_argument("--dry-run", action="store_true",
                        help="Show what would be installed without doing it")
    parser.add_argument("--json", action="store_true",
                        help="Output result as JSON")
    parser.add_argument("--runtime-only", action="store_true",
                        help="Only sync runtime deps (skip dev/testing/docs)")
    parser.add_argument("--list-wheels", action="store_true",
                        help="Print as JSON the wheels a C3 needs for the lock, and exit")
    parser.add_argument("--payload-wheel", metavar="NAME==VERSION",
                        help="Print the path of the payload's wheel if its sha256 is the lock's, and exit")
    parser.add_argument("-v", "--verbose", action="store_true",
                        help="Verbose logging")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="[venv_sync] %(message)s",
    )
    lock = args.lock or LOCAL_LOCK

    if args.list_wheels:
        try:
            with open(lock) as f:
                print(json.dumps(list_wheels(f.read()), indent=1))
        except (OSError, ValueError) as e:  # tomllib's error is a ValueError
            log.error("%s", e)
            sys.exit(1)
        return

    if args.payload_wheel:
        name, _, version = args.payload_wheel.partition("==")
        try:
            with open(lock) as f:
                url, sha = lock_wheel(f.read(), name, version)
        except (OSError, ValueError):
            return
        path = payload_wheel(payload_dir(lock), url, sha) if url else ""
        if path:
            print(path)
        return

    result = ensure_venv(
        check_only=args.check_only,
        dry_run=args.dry_run,
        lock_path=args.lock,
        runtime_only=args.runtime_only,
    )

    if args.json:
        print(json.dumps(result, indent=2))
    else:
        if result.get("error"):
            print(f"ERROR: {result['error']}")
        elif result.get("synced"):
            if result.get("cached"):
                print(f"venv in sync (cached, hash {result['hash']})")
            else:
                checked = result.get("checked", 0)
                msg = f"venv in sync (checked {checked} packages)" if checked else "venv in sync"
                print(msg)
                for pkg in result.get("installed", []):
                    print(f"  {pkg['action']}: {pkg['name']}=={pkg['version']}")
        else:
            print("venv OUT OF SYNC")
            for act in result.get("actions", []):
                label = "upgrade" if act.get("installed") else "install"
                old = act.get("installed", "")
                print(f"  {label}: {act['name']} {old + ' → ' if old else ''}{act['needed']}")
            for pkg in result.get("installed", []):
                print(f"  installed: {pkg['name']}=={pkg['version']}")
            for pkg in result.get("failed", []):
                print(f"  FAILED: {pkg['name']}=={pkg['version']}: {pkg['error']}")

    if args.check_only:
        sys.exit(0 if result.get("synced") else 1)


if __name__ == "__main__":
    main()
