#!/usr/bin/env bash
# Give AGNOS 12.8's reset and setup screens what they need: Weston (boot_patch.sh §5 masks it) and the stock
# raylib/pyray files (venv_sync writes over them). Run by the uninstall path (§5b); Weston is masked again by
# a later catpilot boot.
trap 'sudo mount -o remount,ro / 2>/dev/null' EXIT
sudo mount -o remount,rw /
sudo systemctl unmask weston
sudo rm -f /etc/systemd/system/weston-ready.service   # §5's stub; the stock unit is in /usr/lib
sudo systemctl daemon-reload
sudo systemctl reenable weston weston-ready
# The screens' Python files; time-limited so the uninstall always goes on.
timeout -k 5 30 "${C3_COMPAT_PYTHON:-/usr/local/venv/bin/python3}" "$(dirname "$0")/raylib_patch.py" --restore-stock
