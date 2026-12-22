#!/usr/bin/env bash
#
# install.sh — Install openpilot-plugins onto a device or local openpilot tree.
#
# What it does:
#   1. Check out the plugins branch that matches catpilot's, if there is one
#   2. Copy each plugins/*/ → /data/plugins-runtime/ (runtime plugin packages),
#      keeping data/, .disabled and .enforced, and remove retired plugins
#   3. Inject the plugins' cereal schemas and services into the openpilot tree
#   4. Leave .needs_restart, so plugind restarts plugin processes and the UI offroad
#
# The repo has no overlays/ directory any more, so the overlay_ui / overlay_opendbc
# steps find nothing to copy; restore_removed_overlays only cleans up a device that
# still has a manifest of files an old version overlaid.
#
# openpilot >= 0.11.2 keeps its sources under <root>/openpilot/ (cereal, selfdrive,
# system, ...); older trees have them at <root>/. $OP_PKG points at whichever
# layout is present and every tree path below goes through it.
#
# Usage:
#   bash install.sh                  # Auto-detect openpilot location
#   bash install.sh --dry-run        # Preview actions without writing
#   bash install.sh --target /path   # Specify openpilot root
#   bash install.sh --help

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DRY_RUN=false
OPENPILOT_ROOT=""
PLUGINS_DEST="/data/plugins-runtime"

usage() {
  echo "Usage: install.sh [OPTIONS]"
  echo ""
  echo "Install openpilot-plugins framework and plugin packages."
  echo ""
  echo "Options:"
  echo "  --dry-run        Preview actions without writing files"
  echo "  --target PATH    Specify openpilot root directory"
  echo "  --plugins-dir P  Specify plugins destination (default: /data/plugins-runtime)"
  echo "  --help           Show this help"
  exit 0
}

log()  { echo "[install] $*"; }
warn() { echo "[install] WARNING: $*" >&2; }
err()  { echo "[install] ERROR: $*" >&2; exit 1; }

# One-way migration off the removed mapd plugin (mapd_migrate, used around
# overlay_cereal below). Function definitions only.
# shellcheck source=install.d/mapd_migration.sh
source "$SCRIPT_DIR/install.d/mapd_migration.sh"
# Removal of retired plugins' runtime dirs (retire_plugins, called after install_plugins).
# shellcheck source=install.d/retire_plugins.sh
source "$SCRIPT_DIR/install.d/retire_plugins.sh"
# pyzmq delivery for the plugin bus (ensure_pyzmq, called before the final restart signal).
# shellcheck source=install.d/pyzmq_check.sh
source "$SCRIPT_DIR/install.d/pyzmq_check.sh"

# Parse arguments
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)     DRY_RUN=true; shift ;;
    --target)      OPENPILOT_ROOT="$2"; shift 2 ;;
    --plugins-dir) PLUGINS_DEST="$2"; shift 2 ;;
    --help|-h)     usage ;;
    *)             err "Unknown option: $1" ;;
  esac
done

# Detect openpilot root
if [[ -z "$OPENPILOT_ROOT" ]]; then
  if [[ -d /data/openpilot/openpilot/selfdrive ]] || [[ -d /data/openpilot/selfdrive ]]; then
    OPENPILOT_ROOT="/data/openpilot"
  elif [[ -d "$HOME/openpilot/openpilot/selfdrive" ]] || [[ -d "$HOME/openpilot/selfdrive" ]]; then
    OPENPILOT_ROOT="$HOME/openpilot"
  else
    err "Cannot find openpilot. Use --target /path/to/openpilot"
  fi
fi

# Source package root: <root>/openpilot (0.11.2+) or <root> (older layout)
if [[ -d "$OPENPILOT_ROOT/openpilot/selfdrive" ]]; then
  OP_PKG="$OPENPILOT_ROOT/openpilot"
  OP_PKG_REL="openpilot/"   # prefix for repo-relative paths (git checkout, manifests)
elif [[ -d "$OPENPILOT_ROOT/selfdrive" ]]; then
  OP_PKG="$OPENPILOT_ROOT"
  OP_PKG_REL=""
else
  err "Not a valid openpilot tree: $OPENPILOT_ROOT (missing openpilot/selfdrive/ or selfdrive/)"
fi

log "openpilot root: $OPENPILOT_ROOT (sources: ${OP_PKG_REL:-./})"
log "plugins dest:   $PLUGINS_DEST"
$DRY_RUN && log "DRY RUN — no files will be written"

# --- Align plugins branch with catpilot branch ---
align_branch() {
  # Only align if both repos are git repos
  if [[ ! -d "$OPENPILOT_ROOT/.git" ]] || [[ ! -d "$SCRIPT_DIR/.git" ]]; then
    return
  fi

  local catpilot_branch
  catpilot_branch="$(git -C "$OPENPILOT_ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null)" || return
  local plugins_branch
  plugins_branch="$(git -C "$SCRIPT_DIR" rev-parse --abbrev-ref HEAD 2>/dev/null)" || return

  if [[ "$catpilot_branch" != "$plugins_branch" ]]; then
    # Check if the matching branch exists in plugins repo
    if git -C "$SCRIPT_DIR" rev-parse --verify "origin/$catpilot_branch" &>/dev/null; then
      log "Branch alignment: plugins $plugins_branch → $catpilot_branch (matching catpilot)"
      if ! $DRY_RUN; then
        git -C "$SCRIPT_DIR" fetch origin "$catpilot_branch" --quiet 2>/dev/null || true
        git -C "$SCRIPT_DIR" checkout "$catpilot_branch" --quiet 2>/dev/null || true
        git -C "$SCRIPT_DIR" reset --hard "origin/$catpilot_branch" --quiet 2>/dev/null || true
      fi
    else
      warn "Branch '$catpilot_branch' not found in plugins repo — staying on $plugins_branch"
    fi
  fi
}

align_branch

# --- Hook-site verification ---
verify_hooks() {
  local missing=0

  # Check for hooks import in key control files
  local hooks_import="from openpilot.selfdrive.plugins.hooks import hooks"

  for file in \
    "$OP_PKG/selfdrive/controls/controlsd.py" \
    "$OP_PKG/selfdrive/controls/lib/longitudinal_planner.py" \
    "$OP_PKG/system/manager/manager.py"; do
    if [[ -f "$file" ]]; then
      if ! grep -q "selfdrive.plugins" "$file" 2>/dev/null; then
        warn "Hook call site missing in: ${file#$OPENPILOT_ROOT/}"
        missing=$((missing + 1))
      fi
    else
      warn "File not found: ${file#$OPENPILOT_ROOT/}"
      missing=$((missing + 1))
    fi
  done

  if [[ $missing -gt 0 ]]; then
    warn ""
    warn "Your openpilot tree is missing $missing hook call sites."
    warn "Plugins will install but won't activate until hook call sites"
    warn "are added to controlsd.py, longitudinal_planner.py, and manager.py."
    warn "See docs/HOOK_INTEGRATION_POINTS.md for details."
    warn ""
  fi
}

verify_hooks

# --- 1. Overlay framework modules ---
# --- 1. Overlay UI modules ---
overlay_ui() {
  local src="$SCRIPT_DIR/overlays/selfdrive/ui"
  if [[ ! -d "$src" ]]; then return; fi
  local dst="$OP_PKG/selfdrive/ui"

  log "Overlaying UI: ${OP_PKG_REL}selfdrive/ui/"

  if $DRY_RUN; then
    find "$src" -type f -name '*.py' | while read -r f; do
      echo "  COPY ${f#$SCRIPT_DIR/} → ${dst#$OPENPILOT_ROOT/}/${f##$src/}"
    done
    return
  fi

  # Recursively copy all .py files, preserving directory structure
  find "$src" -type f -name '*.py' | while read -r f; do
    local rel="${f#$src/}"
    local target_dir="$dst/$(dirname "$rel")"
    mkdir -p "$target_dir"
    cp -v "$f" "$target_dir/" 2>/dev/null || true
  done
}

# --- 2. Overlay cereal schema + inject plugin schemas/services ---
overlay_cereal() {
  local cereal_dir="$OP_PKG/cereal"

  $DRY_RUN && return

  # Inject plugin cereal schemas (custom.capnp + log.capnp)
  local capnp_script="$SCRIPT_DIR/plugins/custom_capnp.py"
  if [[ -f "$capnp_script" ]] && [[ -d "$cereal_dir" ]]; then
    python3 "$capnp_script" "$cereal_dir" "$PLUGINS_DEST" 2>&1 | while IFS= read -r line; do
      log "$line"
    done
  fi

  # Inject plugin services into cereal/services.py
  local svc_script="$SCRIPT_DIR/plugins/services.py"
  local svc_target="$cereal_dir/services.py"
  if [[ -f "$svc_script" ]] && [[ -f "$svc_target" ]]; then
    python3 "$svc_script" "$svc_target" "$PLUGINS_DEST" 2>&1 | while IFS= read -r line; do
      log "$line"
    done
  fi


}

# --- 3. Copy plugin packages ---
install_plugins() {
  log "Installing plugins to: $PLUGINS_DEST"

  if $DRY_RUN; then
    for plugin_dir in "$SCRIPT_DIR"/plugins/*/; do
      local name
      name="$(basename "$plugin_dir")"
      if [[ -f "$plugin_dir/plugin.json" ]]; then
        echo "  COPY plugins/$name/ → $PLUGINS_DEST/$name/"
      fi
    done
    return
  fi

  mkdir -p "$PLUGINS_DEST"

  for plugin_dir in "$SCRIPT_DIR"/plugins/*/; do
    local name
    name="$(basename "$plugin_dir")"
    [[ "$name" == "docs" ]] && continue

    if [[ ! -f "$plugin_dir/plugin.json" ]]; then
      warn "Skipping $name — no plugin.json"
      continue
    fi

    local dest="$PLUGINS_DEST/$name"
    if [[ -d "$dest" ]]; then
      log "  Updating: $name"
      # Preserve runtime state across reinstalls:
      #   data/     — persistent plugin params (survive reboot/reinstall)
      #   .disabled — user preference marker
      local had_data=false
      if [[ -d "$dest/data" ]]; then
        mv "$dest/data" "/tmp/_plugin_data_$$"
        had_data=true
      fi
      local was_disabled=false was_enforced=false
      [[ -f "$dest/.disabled" ]] && was_disabled=true
      [[ -f "$dest/.enforced" ]] && was_enforced=true
      rm -rf "$dest"
      cp -r "$plugin_dir" "$dest"
      if $had_data; then
        # The repo copy may ship a data/ skeleton; the preserved params must
        # replace it, not nest inside it.
        rm -rf "$dest/data"
        mv "/tmp/_plugin_data_$$" "$dest/data"
      fi
      if $was_disabled; then
        touch "$dest/.disabled"
      fi
      if $was_enforced; then
        touch "$dest/.enforced"
      fi
    else
      log "  Installing: $name"
      cp -r "$plugin_dir" "$dest"
    fi
  done
}

overlay_opendbc() {
  local src="$SCRIPT_DIR/overlays/opendbc"
  if [[ ! -d "$src" ]]; then return; fi
  local dst="$OPENPILOT_ROOT/opendbc_repo/opendbc"

  log "Overlaying opendbc: opendbc/"

  if $DRY_RUN; then
    find "$src" -type f -name '*.py' | while read -r f; do
      echo "  COPY ${f#$SCRIPT_DIR/} → opendbc_repo/opendbc/${f#$src/}"
    done
    return
  fi

  find "$src" -type f -name '*.py' | while read -r f; do
    local rel="${f#$src/}"
    local target_dir="$dst/$(dirname "$rel")"
    mkdir -p "$target_dir"
    cp -v "$f" "$target_dir/" 2>/dev/null || true
  done
}

overlay_ui
overlay_opendbc
install_plugins
# pace_lift and lane_keeping were removed from the repo (2026-12-22). Neither had
# cereal slots or services, so their runtime dirs can go before the cereal step.
retire_plugins || warn "retired plugins not removed"

# Mark enforced plugins (always-on, greyed-out in Plugins panel)
#
# ORDERING (critical): this runs AFTER install_plugins (which populates
# $PLUGINS_DEST and preserves any pre-existing .disabled markers) but BEFORE
# overlay_cereal. custom_capnp.py and services.py both SKIP plugins carrying
# .disabled — custom_capnp.py even reverts their slot back to the
# CustomReservedN stub. Clearing .disabled after the injection would leave an
# enforced plugin running against a cereal tree that has no schema or service
# for it (plugin up, its slot struct and services absent, its consumers
# crash-looping) until a second install run happened to fix it. The mapd
# migration below relies on the same rule in reverse: it sets mapd's .disabled
# BEFORE the cereal step so that step reverts mapd's slots 17-19.
if [[ -f /TICI ]] && [[ -d "$PLUGINS_DEST/c3_compat" ]]; then
  if $DRY_RUN; then
    echo "  ENFORCE c3_compat (touch .enforced)"
  else
    touch "$PLUGINS_DEST/c3_compat/.enforced"
  fi
fi
# The mapd plugin was removed from the repo (2026-11-21; OSM data now comes only
# from speedlimitd's local tile reader). install_plugins never deletes a runtime
# dir that vanished from the repo, and deleting it outright would break cereal
# at the next boot (slots 17-19 keep referencing mapd's standalone types, which
# catpilot's builder.py strips). mapd_migrate wraps the cereal step: disable
# mapd, run overlay_cereal (which reverts slots 17-19), verify the revert, and
# only then delete $PLUGINS_DEST/mapd; on any failure it restores mapd and
# warns. The mapd binary and tiles under the media dir are left in place.
# See install.d/mapd_migration.sh and
# docs/superpowers/plans/2026-11-21-remove-mapd.md (R5).
mapd_migrate overlay_cereal

# Copy shared modules to plugins-runtime root so all plugins can import them
for shared_mod in config.py fonts.py; do
  if [[ -f "$SCRIPT_DIR/plugins/$shared_mod" ]] && ! $DRY_RUN; then
    cp "$SCRIPT_DIR/plugins/$shared_mod" "$PLUGINS_DEST/$shared_mod"
    log "Installed shared $shared_mod to $PLUGINS_DEST/"
  fi
done

# --- Restore stock files for removed overlays ---
restore_removed_overlays() {
  local manifest="$PLUGINS_DEST/.overlay_manifest"
  local new_manifest="$PLUGINS_DEST/.overlay_manifest.new"

  # Build current overlay file list (relative to openpilot root)
  : > "$new_manifest"
  for overlay_dir in "$SCRIPT_DIR/overlays/selfdrive"; do
    if [[ -d "$overlay_dir" ]]; then
      find "$overlay_dir" -type f -name '*.py' | while read -r f; do
        echo "${OP_PKG_REL}selfdrive/${f#$overlay_dir/}" >> "$new_manifest"
      done
    fi
  done
  if [[ -d "$SCRIPT_DIR/overlays/opendbc" ]]; then
    find "$SCRIPT_DIR/overlays/opendbc" -type f -name '*.py' | while read -r f; do
      echo "opendbc_repo/opendbc/${f#$SCRIPT_DIR/overlays/opendbc/}" >> "$new_manifest"
    done
  fi
  sort -o "$new_manifest" "$new_manifest"

  # Compare with previous manifest and restore removed files
  if [[ -f "$manifest" ]]; then
    local restored=0
    while IFS= read -r old_file; do
      if ! grep -qxF "$old_file" "$new_manifest"; then
        if git -C "$OPENPILOT_ROOT" checkout -- "$old_file" 2>/dev/null; then
          log "  Restored stock: $old_file"
          restored=$((restored + 1))
        fi
      fi
    done < "$manifest"
    if [[ $restored -gt 0 ]]; then
      log "Restored $restored stock file(s) from removed overlays"
    fi
  fi

  mv "$new_manifest" "$manifest"
}

if ! $DRY_RUN; then
  restore_removed_overlays
fi

# pyzmq for the plugin bus: openpilot 1.0 dropped it from its lock (no-op when it matches)
ensure_pyzmq

# Clear stale .pyc caches for all overlaid directories
if ! $DRY_RUN; then
  for dir in \
    "$OP_PKG/selfdrive/plugins" \
    "$OP_PKG/selfdrive/ui" \
    "$OPENPILOT_ROOT/opendbc_repo/opendbc/car" \
    "$OP_PKG/cereal" \
    "$PLUGINS_DEST"; do
    find "$dir" -name '__pycache__' -type d -exec rm -rf {} + 2>/dev/null || true
  done
  # Signal plugind to restart plugin processes and UI when offroad
  touch "$PLUGINS_DEST/.needs_restart"
fi

if $DRY_RUN; then
  log "Dry run complete. Re-run without --dry-run to apply."
else
  log "Installation complete."
  log ""
  log "Plugin processes and UI will auto-restart when offroad."
  log "Disable a plugin:  touch $PLUGINS_DEST/<name>/.disabled"
  log "Re-enable:         rm $PLUGINS_DEST/<name>/.disabled"
fi
