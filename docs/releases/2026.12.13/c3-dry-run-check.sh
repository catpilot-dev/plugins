#!/bin/bash
# State check for the Task 3 dry run (read-only)
G="git -c safe.directory=/data/openpilot -C /data/openpilot"; P="git -c safe.directory=/data/plugins -C /data/plugins"
echo "uptime=$(cut -d. -f1 /proc/uptime)s rootfs=$(findmnt -no OPTIONS / | cut -d, -f1)"
echo "catpilot=$($G rev-parse --abbrev-ref HEAD) $($G rev-parse --short=10 HEAD)  plugins=$($P rev-parse --abbrev-ref HEAD) $($P rev-parse --short=10 HEAD)  cod=$(cat /data/connect-on-device/VERSION)"
echo "DisableUpdates=$(cat /data/params/d/DisableUpdates 2>/dev/null) UpdaterState=$(cat /data/params/d/UpdaterState 2>/dev/null) UpdateAvailable=$(cat /data/params/d/UpdateAvailable 2>/dev/null)"
echo "--- processes (pid etime)"
ps -eo pid,etime,args | grep -E "[m]anager.py|[p]lugind|selfdrive.ui.ui|[s]peedlimitd|[m]apd|[s]erver.py|[u]pdated|[m]odeld|[c]ontrolsd|[p]andad|[l]oggerd|[s]sd_|[s]cons" | grep -v grep | cut -c1-140
echo "--- runtime"; ls /data/plugins-runtime | tr '\n' ' '; echo; ls -a /data/plugins-runtime/*/.disabled 2>/dev/null
echo "--- plugin logs with errors"; for f in /tmp/plugin_logs/*; do n=$(grep -ciE "traceback|error" "$f" 2>/dev/null); [ "$n" != "0" ] && echo "$(basename $f): $n"; done
echo "--- cereal mapd entries: $(grep -c mapd /data/openpilot/openpilot/cereal/services.py)"
echo "--- COD health: $(curl -s -m 5 -o /dev/null -w '%{http_code}' http://localhost/health)"
