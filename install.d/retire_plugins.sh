# shellcheck shell=bash
#
# install.d/retire_plugins.sh — remove the runtime dirs of retired plugins.
#
# Sourced by install.sh. Function definitions ONLY: sourcing this file has no
# side effects. Test: plugins/tests/test_retire_plugins.py.
#
# install_plugins never deletes a runtime plugin dir that vanished from the
# repo, so a device would keep loading the old copy. This removes a fixed list
# of ids, data/ and markers included. It is not a generic prune: the runtime dir
# holds files that are in no repo (config.py, .pids/, logs). Only list plugins
# without cereal slots or services here: those need a revert before the delete
# (see mapd_migration.sh).
#
# Inputs (install.sh globals): PLUGINS_DEST, DRY_RUN (true/false).

# pace_lift: upstream's AccelBoost covers it (openpilot 1.0).
# lane_keeping: the BMW lateral controller tracks the model's curvature directly.
_RETIRED_PLUGINS=(pace_lift lane_keeping)

_retire_log() {
  if declare -F log >/dev/null; then log "$@"; else echo "[install] $*"; fi
}

_retire_warn() {
  if declare -F warn >/dev/null; then warn "$@"; else echo "[install] WARNING: $*" >&2; fi
}

# Returns 1 without touching anything when PLUGINS_DEST is empty or the root
# dir. A failed delete only warns (retried on the next run) and returns 0:
# install.sh runs under `set -euo pipefail` at every boot and its later steps
# must still run.
retire_plugins() {
  local dest="${PLUGINS_DEST:-}" id dir
  while [[ "$dest" == */ ]]; do dest="${dest%/}"; done
  if [[ -z "$dest" ]]; then
    _retire_warn "retire_plugins: refusing to run with PLUGINS_DEST='${PLUGINS_DEST:-}'"
    return 1
  fi

  for id in "${_RETIRED_PLUGINS[@]}"; do
    dir="$dest/$id"
    [[ -d "$dir" ]] || continue
    if [[ "${DRY_RUN:-false}" == true ]]; then
      echo "  REMOVE retired plugin $dir"
    elif rm -rf "$dir"; then
      _retire_log "Removed retired plugin $dir"
    else
      _retire_warn "could not remove retired plugin $dir; will retry on the next install"
    fi
  done
  return 0
}
