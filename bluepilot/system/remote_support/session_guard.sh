#!/usr/bin/env bash
# Root side of a remote support session (bluepilot/system/remote_support): runs tailscaled while the process that
# started the session lives, and stops it as soon as that process is gone, even if it was killed without warning.
# sudo drops a parent-death signal, so the owner is watched here instead. systemd runs this script as the
# bp-remote-support unit with RuntimeMaxSec, and stopping the unit stops tailscaled with it.
#
# usage: session_guard.sh OWNER_PID OWNER_STARTTIME TAILSCALED [ARGS...]
#   OWNER_STARTTIME is field 22 of /proc/OWNER_PID/stat, so a reused pid is not mistaken for the owner.
owner=$1 owner_start=$2
shift 2

# field 22 is the 20th after the ")" that closes the process name (a name may hold spaces)
alive() { [ "$(awk '{sub(/.*\) /, ""); print $20}' "/proc/$owner/stat" 2>/dev/null)" = "$owner_start" ]; }

"$@" &
ts=$!
trap 'kill "$ts" 2>/dev/null; wait "$ts"; exit 0' TERM INT
while alive && kill -0 "$ts" 2>/dev/null; do
  sleep 1
done
kill "$ts" 2>/dev/null
wait "$ts"
