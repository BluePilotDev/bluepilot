#!/usr/bin/env bash
# Start the BluePilot ACBM daemon after boot, supervised, in tmux session `acbm`.
#
# Shipped in the fork tree at tools/device/acbm_autostart.sh and called from launch_openpilot.sh
# at boot (a manual /data copy on a stock install can also be called from /data/continue.sh):
#
#   timeout 5 bash tools/device/acbm_autostart.sh >/dev/null 2>&1 || true
#
# Modes:
#   acbm_autostart.sh              start the supervisor in tmux if it is not already running
#   acbm_autostart.sh --supervise  (run inside tmux) wait for the adapter, run the daemon, restart it
#
# Off switch:   touch /data/acbm_autostart.disabled   (checked at boot and before every restart)
# Debug switch: touch /data/acbm.debug                (appends --debug on next daemon start)
# Extra flags:  /data/acbm.extra_flags                (optional extra CLI flags; falls back to legacy /data/hs2_icbm.extra_flags)
# Paths:        overridable with ACBM_<NAME> env vars.

set -u

DAEMON=${ACBM_DAEMON:-/data/openpilot/tools/device/acbm_daemon.py}
[ -e "$DAEMON" ] || [ "${ACBM_DAEMON:-}" ] || DAEMON=/data/acbm_daemon.py
PY=${ACBM_PY:-/usr/local/venv/bin/python}
PORT=${ACBM_PORT:-/dev/ttyACM0}
SESSION=${ACBM_SESSION:-acbm}
DISABLE=${ACBM_DISABLE:-/data/acbm_autostart.disabled}
[ "$DISABLE" = "/data/acbm_autostart.disabled" ] && LEGACY_DISABLE=/data/hs2_icbm_autostart.disabled || LEGACY_DISABLE=""
DEBUG_FILE=${ACBM_DEBUG_FILE:-/data/acbm.debug}
[ "$DEBUG_FILE" = "/data/acbm.debug" ] && LEGACY_DEBUG_FILE=/data/hs2_icbm.debug || LEGACY_DEBUG_FILE=""
EXTRA_FLAGS_FILE=${ACBM_EXTRA_FLAGS_FILE:-/data/acbm.extra_flags}
[ "$EXTRA_FLAGS_FILE" = "/data/acbm.extra_flags" ] && LEGACY_EXTRA_FLAGS_FILE=/data/hs2_icbm.extra_flags || LEGACY_EXTRA_FLAGS_FILE=""
LOG=${ACBM_LOG:-/data/acbm_live.log}
JSONL=${ACBM_JSONL:-/data/acbm_live.jsonl}
ARCHIVE=${ACBM_ARCHIVE:-/data/acbm_logs}
SUPLOG=${ACBM_SUPLOG:-/data/acbm_supervisor.log}
KEEP=${ACBM_KEEP:-30}
FLAGS=${ACBM_FLAGS:-"--live-tx --confirm-tx --vtsc --no-mtsc --lead-prebrake --antisurge --auto-resume --saved-restore --dynamic-gap --dashcam-lock --status-interval-s 5"}

say() { echo "$(date -u +%FT%TZ) up=$(cut -d' ' -f1 /proc/uptime)s $*" >> "$SUPLOG"; }

disabled_by() {
  if [ -e "$DISABLE" ]; then echo "$DISABLE"; return 0; fi
  if [ -n "$LEGACY_DISABLE" ] && [ -e "$LEGACY_DISABLE" ]; then echo "$LEGACY_DISABLE"; return 0; fi
  return 1
}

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
  local f=""
  if [ -e "$EXTRA_FLAGS_FILE" ]; then
    [ -s "$EXTRA_FLAGS_FILE" ] || return 0
    f="$EXTRA_FLAGS_FILE"
  elif [ -n "$LEGACY_EXTRA_FLAGS_FILE" ] && [ -s "$LEGACY_EXTRA_FLAGS_FILE" ]; then
    f="$LEGACY_EXTRA_FLAGS_FILE"
  else
    return 0
  fi
  sed -e 's/#.*$//' -e '/^[[:space:]]*$/d' "$f" | tr '\n' ' '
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
  local off_by
  while true; do
    if off_by=$(disabled_by); then say "disabled by $off_by; supervisor exits"; exit 0; fi
    if [ ! -e "$DAEMON" ]; then say "no $DAEMON; retry in 30 s"; sleep 30; continue; fi
    if [ ! -e "$PORT" ]; then
      if [ "$port_wait_logged" = 0 ]; then say "no $PORT yet; waiting for the slcan adapter"; port_wait_logged=1; fi
      sleep 5; continue
    fi
    port_wait_logged=0
    local flags="$FLAGS"
    if [ -e "$DEBUG_FILE" ] || { [ -n "$LEGACY_DEBUG_FILE" ] && [ -e "$LEGACY_DEBUG_FILE" ]; }; then
      flags="$flags --debug"
    fi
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

disabled_by >/dev/null && exit 0
tmux has-session -t "=$SESSION" 2>/dev/null && exit 0
# Prevent dual-daemon /dev/ttyACM0 collision on in-place upgrade from legacy hs2_icbm session.
if [ "$SESSION" = "acbm" ] && tmux has-session -t "=hs2_icbm" 2>/dev/null; then
  tmux kill-session -t "=hs2_icbm" 2>/dev/null || true
  sleep 0.5
fi
SELF=$(readlink -f "$0")
# tmux is already running openpilot's session, so pass every resolved path explicitly.
ENVS=""
for k in DAEMON PY PORT SESSION DISABLE DEBUG_FILE EXTRA_FLAGS_FILE LOG JSONL ARCHIVE SUPLOG KEEP FLAGS; do
  ENVS+="ACBM_$k=$(printf %q "${!k}") "
done
tmux new-session -d -s "$SESSION" "env $ENVS /bin/bash $(printf %q "$SELF") --supervise"
exit 0
