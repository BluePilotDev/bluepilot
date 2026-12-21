#!/usr/bin/env bash
# Start the HS2 ICBM daemon after boot, supervised, in tmux session `hs2_icbm`.
#
# Shipped in the fork tree at tools/device/hs2_icbm_autostart.sh and called from launch_openpilot.sh
# at boot (a manual /data copy on a stock install can also be called from /data/continue.sh):
#
#   timeout 5 bash tools/device/hs2_icbm_autostart.sh >/dev/null 2>&1 || true
#
# Modes:
#   hs2_icbm_autostart.sh              start the supervisor in tmux if it is not already running
#   hs2_icbm_autostart.sh --supervise  (run inside tmux) wait for the adapter, run the daemon, restart it
#
# Off switch:   touch /data/hs2_icbm_autostart.disabled   (checked at boot and before every restart)
# Debug switch: touch /data/hs2_icbm.debug                (appends --debug on next daemon start)
# Extra flags:  /data/hs2_icbm.extra_flags                (optional extra CLI flags, one or more per line)
# Paths:        overridable with HS2_ICBM_<NAME> env vars.

set -u

DAEMON=${HS2_ICBM_DAEMON:-/data/openpilot/tools/device/hs2_icbm_daemon.py}
[ -e "$DAEMON" ] || [ "${HS2_ICBM_DAEMON:-}" ] || DAEMON=/data/hs2_icbm_daemon.py
PY=${HS2_ICBM_PY:-/usr/local/venv/bin/python}
PORT=${HS2_ICBM_PORT:-/dev/ttyACM0}
SESSION=${HS2_ICBM_SESSION:-hs2_icbm}
DISABLE=${HS2_ICBM_DISABLE:-/data/hs2_icbm_autostart.disabled}
DEBUG_FILE=${HS2_ICBM_DEBUG_FILE:-/data/hs2_icbm.debug}
EXTRA_FLAGS_FILE=${HS2_ICBM_EXTRA_FLAGS_FILE:-/data/hs2_icbm.extra_flags}
LOG=${HS2_ICBM_LOG:-/data/hs2_icbm_live.log}
JSONL=${HS2_ICBM_JSONL:-/data/hs2_icbm_live.jsonl}
ARCHIVE=${HS2_ICBM_ARCHIVE:-/data/hs2_icbm_logs}
SUPLOG=${HS2_ICBM_SUPLOG:-/data/hs2_icbm_supervisor.log}
KEEP=${HS2_ICBM_KEEP:-30}
FLAGS=${HS2_ICBM_FLAGS:-"--live-tx --confirm-tx --vtsc --no-mtsc --lead-prebrake --antisurge --auto-resume --saved-restore --dynamic-gap --dashcam-lock --status-interval-s 5"}

say() { echo "$(date -u +%FT%TZ) up=$(cut -d' ' -f1 /proc/uptime)s $*" >> "$SUPLOG"; }

archive_logs() {
  # Boot clock can read an older date until time sync, so archives are numbered, not dated.
  [ -s "$LOG" ] || [ -s "$JSONL" ] || return 0
  mkdir -p "$ARCHIVE"
  local last n
  last=$(ls "$ARCHIVE" 2>/dev/null | sed -n 's/^\([0-9]\{1,\}\)\..*/\1/p' | sort -n | tail -1)
  n=$(( 10#${last:-0} + 1 ))
  [ -e "$LOG" ] && mv "$LOG" "$ARCHIVE/$n.log"
  [ -e "$JSONL" ] && mv "$JSONL" "$ARCHIVE/$n.jsonl"
  say "archived previous logs as $ARCHIVE/$n.*"
  ls "$ARCHIVE" | sed -n 's/^\([0-9]\{1,\}\)\..*/\1/p' | sort -un | awk -v keep="$KEEP" '{a[NR]=$0} END {for (i=1; i<=NR-keep; i++) print a[i]}' | while read -r old; do
    rm -f "$ARCHIVE/$old.log" "$ARCHIVE/$old.jsonl"
  done
}

read_extra_flags() {
  [ -s "$EXTRA_FLAGS_FILE" ] || return 0
  sed -e 's/#.*$//' -e '/^[[:space:]]*$/d' "$EXTRA_FLAGS_FILE" | tr '\n' ' '
}

clear_stale_control_file() {
  local extra ctrl="" prev="" tok
  extra=$(read_extra_flags)
  for tok in $FLAGS $extra; do
    if [ "$prev" = "--control" ]; then ctrl="$tok"; break; fi
    case "$tok" in --control=*) ctrl="${tok#--control=}"; break ;; esac
    prev="$tok"
  done
  if [ -n "$ctrl" ] && [ -e "$ctrl" ]; then
    rm -f "$ctrl"
    say "removed stale control file $ctrl"
  fi
}

supervise() {
  say "supervisor start (pid $$)"
  archive_logs
  clear_stale_control_file
  local backoff=5
  local port_wait_logged=0
  while true; do
    if [ -e "$DISABLE" ]; then say "disabled by $DISABLE; supervisor exits"; exit 0; fi
    if [ ! -e "$DAEMON" ]; then say "no $DAEMON; retry in 30 s"; sleep 30; continue; fi
    if [ ! -e "$PORT" ]; then
      if [ "$port_wait_logged" = 0 ]; then say "no $PORT yet; waiting for the slcan adapter"; port_wait_logged=1; fi
      sleep 5; continue
    fi
    port_wait_logged=0
    local flags="$FLAGS"
    [ -e "$DEBUG_FILE" ] && flags="$flags --debug"
    local extra
    extra=$(read_extra_flags)
    [ -n "$extra" ] && flags="$flags $extra"
    local started=$SECONDS
    say "daemon start: $(md5sum "$DAEMON" | cut -c1-8) --port $PORT $flags"
    # shellcheck disable=SC2086
    "$PY" -u "$DAEMON" --port "$PORT" $flags --log-jsonl "$JSONL" 2>&1 | tee -a "$LOG"
    local rc=${PIPESTATUS[0]}
    say "daemon exit rc=$rc after $(( SECONDS - started )) s"
    if (( SECONDS - started > 60 )); then backoff=5; else backoff=$(( backoff * 2 > 60 ? 60 : backoff * 2 )); fi
    sleep "$backoff"
  done
}

if [ "${1:-}" = "--supervise" ]; then
  supervise
  exit 0
fi

[ -e "$DISABLE" ] && exit 0
tmux has-session -t "=$SESSION" 2>/dev/null && exit 0
SELF=$(readlink -f "$0")
# tmux is already running openpilot's session, so pass every resolved path explicitly.
ENVS=""
for k in DAEMON PY PORT SESSION DISABLE DEBUG_FILE EXTRA_FLAGS_FILE LOG JSONL ARCHIVE SUPLOG KEEP FLAGS; do
  ENVS+="HS2_ICBM_$k=$(printf %q "${!k}") "
done
tmux new-session -d -s "$SESSION" "env $ENVS /bin/bash $(printf %q "$SELF") --supervise"
exit 0
