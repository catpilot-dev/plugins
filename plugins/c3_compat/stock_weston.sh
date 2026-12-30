#!/usr/bin/env bash
# Undo boot_patch.sh §5: AGNOS 12.8's reset and setup screens are Wayland clients and need Weston.
# Run by the uninstall path (§5b). A later catpilot boot masks Weston again.
trap 'sudo mount -o remount,ro / 2>/dev/null' EXIT
sudo mount -o remount,rw /
sudo systemctl unmask weston
sudo rm -f /etc/systemd/system/weston-ready.service   # §5's stub; the stock unit is in /usr/lib
sudo systemctl daemon-reload
sudo systemctl reenable weston weston-ready
