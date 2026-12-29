#!/usr/bin/env bash

# BluePilot: A-ICBM autostart (inert unless AcbmEnabled=1)
timeout 5 bash "$(dirname "$0")/bluepilot/acbm/acbm_autostart.sh" >/dev/null 2>&1 || true
# End BluePilot

exec ./launch_chffrplus.sh
