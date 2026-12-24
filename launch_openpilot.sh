#!/usr/bin/env bash

# BluePilot ACBM autostart: starts the tmux supervisor if an slcan adapter is attached, then returns.
# Off switch: touch /data/acbm_autostart.disabled
timeout 5 bash "$(dirname "$0")/tools/device/acbm_autostart.sh" >/dev/null 2>&1 || true

exec ./launch_chffrplus.sh
