# pyzmq delivery for the plugin bus. Function definitions only; sourced by install.sh.
#
# catpilot's plugin bus (openpilot/selfdrive/plugins/plugin_bus.py) imports zmq, but openpilot 1.0
# dropped pyzmq from its lock (#39157), so a stock 1.0 venv has none and plugind would die at import.
# Every device gets the same check at every boot (install.sh runs from the launcher): when the
# venv's pyzmq is not the version catpilot's uv.lock pins, pip installs that version.
#
# One pin, one owner: the version is read from $OPENPILOT_ROOT/uv.lock (catpilot's pyproject pins
# pyzmq there; COD's requirements.txt carries the same number so the two checks never reinstall each
# other). On the comma three c3_compat's venv_sync installs the same locked wheel, hash-checked; this
# check is then a no-op.
#
# A release checkout ships the wheel in payload/wheels: used instead of the network when its sha256
# is uv.lock's (venv_sync.py --payload-wheel).
#
# Never blocks or kills the boot: short pip timeouts, and with no network (or any failure) it logs
# loudly to stderr (install.sh's output lands in /tmp/plugin_install.log) and writes
# $PLUGINS_DEST/.pyzmq_missing; the next boot retries. The marker is removed on success.
#
# Test hooks: PLUGINS_FORCE_PYZMQ_CHECK=1 (run off-device), PLUGINS_VENV_PY (the venv's python).

# pyzmq_locked_version <uv.lock>: the pinned version, or nothing
pyzmq_locked_version() {
  python3 - "$1" 2>/dev/null <<'PY'
import sys, tomllib
with open(sys.argv[1], 'rb') as f:
    for p in tomllib.load(f).get('package', []):
        if p.get('name') == 'pyzmq':
            print(p['version'])
            break
PY
}

ensure_pyzmq() {
  local py="${PLUGINS_VENV_PY:-/usr/local/venv/bin/python}"
  local marker="$PLUGINS_DEST/.pyzmq_missing"

  # devices only: AGNOS marks itself with /AGNOS
  if [[ ! -f /AGNOS && -z "${PLUGINS_FORCE_PYZMQ_CHECK:-}" ]]; then
    return 0
  fi
  if [[ ! -x "$py" ]]; then
    warn "pyzmq check: no venv python at $py, skipped"
    return 0
  fi

  local pin
  pin="$(pyzmq_locked_version "$OPENPILOT_ROOT/uv.lock" || true)"
  if [[ -z "$pin" ]]; then
    warn "pyzmq check: no pyzmq pin in $OPENPILOT_ROOT/uv.lock, skipped"
    return 0
  fi

  local have
  have="$("$py" -c 'from importlib.metadata import version; print(version("pyzmq"))' 2>/dev/null || true)"
  if [[ "$have" == "$pin" ]]; then
    rm -f "$marker"
    return 0
  fi

  log "pyzmq ${have:-missing}, uv.lock pins $pin"
  if $DRY_RUN; then
    echo "  PIP pyzmq==$pin (venv python $py)"
    return 0
  fi

  # the release payload's wheel when its sha256 is the lock's: no network needed
  local venv_sync whl args=("pyzmq==$pin")
  venv_sync="$(dirname "${BASH_SOURCE[0]}")/../plugins/c3_compat/venv_sync.py"
  whl="$(python3 "$venv_sync" --payload-wheel "pyzmq==$pin" --lock "$OPENPILOT_ROOT/uv.lock" 2>/dev/null || true)"
  [[ -n "$whl" ]] && args=(--no-deps --no-index "$whl")

  local was_ro=""
  if mount | grep -E ' on / .*[(,]ro[,)]' >/dev/null 2>&1; then was_ro=1; fi
  [[ -n "$was_ro" ]] && sudo mount -o remount,rw / 2>/dev/null
  if sudo "$py" -m pip install --disable-pip-version-check --root-user-action=ignore \
       --no-cache-dir --timeout 10 --retries 1 "${args[@]}" >&2; then
    log "pyzmq $pin installed"
    rm -f "$marker"
  else
    warn "pyzmq==$pin NOT installed (offline?): the plugin bus, and with it plugind, cannot start until it is. Retrying at the next boot."
    echo "pyzmq==$pin missing (have ${have:-none}) $(date -u +%FT%TZ 2>/dev/null)" > "$marker" 2>/dev/null || true
  fi
  [[ -n "$was_ro" ]] && sudo mount -o remount,ro / 2>/dev/null
  return 0
}
