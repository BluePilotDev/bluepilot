#!/usr/bin/env bash

# BluePilot: ACBM autostart (inert unless IntelligentCruiseButtonManagement=1 and AcbmEnabled=1)
timeout 5 bash "$(dirname "$0")/bluepilot/acbm/acbm_autostart.sh" >/dev/null 2>&1 || true
# End BluePilot

exec ./launch_chffrplus.sh
