#!/usr/bin/env bash

# HS2 CAN ICBM autostart: starts the tmux supervisor if an slcan adapter is attached, then returns.
# Off switch: touch /data/hs2_icbm_autostart.disabled
timeout 5 bash "$(dirname "$0")/tools/device/hs2_icbm_autostart.sh" >/dev/null 2>&1 || true

exec ./launch_chffrplus.sh
