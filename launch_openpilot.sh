#!/usr/bin/env bash

# BluePilot: A-ICBM autostart (inert unless AicbmEnabled=1)
timeout 5 bash "$(dirname "$0")/bluepilot/aicbm/aicbm_autostart.sh" >/dev/null 2>&1 || true
# End BluePilot

exec ./launch_chffrplus.sh
