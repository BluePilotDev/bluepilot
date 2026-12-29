#!/usr/bin/env bash
# Start the BluePilot A-ICBM daemon after boot, supervised, in tmux session `aicbm`.
#
# Completely inert unless AicbmEnabled=1
# is set in /data/params/d (zero tmux session, zero log files, zero /dev/ttyACM0 access
# for users who have not opted in).
#
# Shipped at bluepilot/aicbm/aicbm_autostart.sh and called from launch_openpilot.sh:
#
#   timeout 5 bash bluepilot/aicbm/aicbm_autostart.sh >/dev/null 2>&1 || true
#
# Modes:
#   aicbm_autostart.sh              start the supervisor in tmux if opted in and not already running
#   aicbm_autostart.sh --supervise  (run inside tmux) wait for the adapter, run the daemon, restart it
#
# Off switch:   touch /data/aicbm_autostart.disabled   (checked at boot and before every restart)
# Debug switch: touch /data/aicbm.debug                (appends --debug on next daemon start)
# Extra flags:  /data/aicbm.extra_flags                (optional extra CLI flags, one or more per line)
# Paths:        overridable with AICBM_<NAME> env vars.

set -u

DAEMON=${AICBM_DAEMON:-/data/openpilot/bluepilot/aicbm/aicbm_daemon.py}
[ -e "$DAEMON" ] || [ "${AICBM_DAEMON:-}" ] || DAEMON=/data/aicbm_daemon.py
PY=${AICBM_PY:-/usr/local/venv/bin/python}
TRANSPORT=${AICBM_TRANSPORT:-auto}
PORT=${AICBM_PORT:-/dev/ttyACM0}
SESSION=${AICBM_SESSION:-aicbm}
PARAMS_DIR=${AICBM_PARAMS_DIR:-/data/params/d}
DISABLE=${AICBM_DISABLE:-/data/aicbm_autostart.disabled}
DEBUG_FILE=${AICBM_DEBUG_FILE:-/data/aicbm.debug}
EXTRA_FLAGS_FILE=${AICBM_EXTRA_FLAGS_FILE:-/data/aicbm.extra_flags}
LOG=${AICBM_LOG:-/data/aicbm_live.log}
JSONL=${AICBM_JSONL:-/data/aicbm_live.jsonl}
ARCHIVE=${AICBM_ARCHIVE:-/data/aicbm_logs}
SUPLOG=${AICBM_SUPLOG:-/data/aicbm_supervisor.log}
KEEP=${AICBM_KEEP:-30}
FLAGS=${AICBM_FLAGS:-"--live-tx --confirm-tx --vtsc --mtsc --lead-prebrake --antisurge --auto-resume --saved-restore --dynamic-gap --dashcam-lock --status-interval-s 5"}

say() { echo "$(date -u +%FT%TZ) up=$(cut -d' ' -f1 /proc/uptime)s $*" >> "$SUPLOG"; }

is_opted_in() {
  [ -z "$PARAMS_DIR" ] && return 0
  # Not gated on stock ICBM: BP 8 clears that param on the TRON cars, which A-ICBM drives through its own adapter.
  [ -r "$PARAMS_DIR/AicbmEnabled" ] || return 1
  local aicbm
  aicbm=$(tr -d '[:space:]' < "$PARAMS_DIR/AicbmEnabled" 2>/dev/null || true)
  [ "$aicbm" = "1" ]
}

resolve_transport_setting() {
  if [ "$TRANSPORT" != "auto" ]; then
    echo "$TRANSPORT"
    return 0
  fi
  if [ -n "$PARAMS_DIR" ] && [ -r "$PARAMS_DIR/AicbmTransport" ]; then
    local val adv="0"
    val=$(tr -d '[:space:]' < "$PARAMS_DIR/AicbmTransport" 2>/dev/null || true)
    if [ "$val" = "1" ] && [ -r "$PARAMS_DIR/ShowAdvancedControls" ]; then
      adv=$(tr -d '[:space:]' < "$PARAMS_DIR/ShowAdvancedControls" 2>/dev/null || true)
    fi
    if [ "$val" = "1" ] && [ "$adv" = "1" ]; then
      echo "panda"
      return 0
    fi
  fi
  # Default (0 / unset / ShowAdvancedControls off): Hardware (USB CAN) — never silently falls back to untested panda.
  echo "slcan"
}

find_slcan_port() {
  if [ -e "$PORT" ]; then
    echo "$PORT"
    return 0
  fi
  if [ "$PORT" = "/dev/ttyACM0" ]; then
    local p
    for p in /dev/ttyACM*; do
      if [ -e "$p" ]; then
        echo "$p"
        return 0
      fi
    done
  fi
  return 1
}

# AGNOS 20 has no udev: a USB CAN adapter shows up as root:root 0600, and the comma user can't open it. Give it the
# access AGNOS 19 gave it (root:dialout 0660). Runs before every daemon start, so also after the adapter is replugged.
ensure_port_access() {
  [ -r "$1" ] && [ -w "$1" ] && return 0
  if sudo -n chown root:dialout "$1" && sudo -n chmod 660 "$1"; then
    say "gave the comma user access to $1"
  else
    say "no access to $1, and could not change that"
  fi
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
  local optin_wait_logged=0
  local usb_grace_done=0
  while true; do
    if [ -e "$DISABLE" ]; then say "disabled by $DISABLE; supervisor exits"; exit 0; fi
    if ! is_opted_in; then
      if [ "$optin_wait_logged" = 0 ]; then say "not opted in (requires AicbmEnabled=1); waiting"; optin_wait_logged=1; fi
      sleep 5; continue
    fi
    optin_wait_logged=0
    if [ ! -e "$DAEMON" ]; then say "no $DAEMON; retry in 30 s"; sleep 30; continue; fi
    local eff_transport active_port=""
    eff_transport=$(resolve_transport_setting)
    local transport_args=()
    if [ "$eff_transport" = "slcan" ]; then
      active_port=$(find_slcan_port || true)
      if [ -z "$active_port" ]; then
        if [ "$port_wait_logged" = 0 ]; then say "no $PORT (/dev/ttyACM*) yet; waiting for the slcan adapter"; port_wait_logged=1; fi
        sleep 5; continue
      fi
      port_wait_logged=0
      ensure_port_access "$active_port"
      transport_args=(--transport slcan --port "$active_port")
    elif [ "$eff_transport" = "panda" ]; then
      port_wait_logged=0
      transport_args=(--transport panda)
    else
      port_wait_logged=0
      # auto: give USB slcan 5 s once after boot to enumerate, then fall back cleanly to Ford panda transport.
      active_port=$(find_slcan_port || true)
      if [ -z "$active_port" ] && [ "$usb_grace_done" = 0 ]; then
        sleep 5
        usb_grace_done=1
        active_port=$(find_slcan_port || true)
      fi
      if [ -n "$active_port" ]; then
        ensure_port_access "$active_port"
        transport_args=(--transport slcan --port "$active_port")
      else
        transport_args=(--transport auto)
      fi
    fi
    local flags="$FLAGS"
    [ -e "$DEBUG_FILE" ] && flags="$flags --debug"
    local extra
    extra=$(read_extra_flags)
    [ -n "$extra" ] && flags="$flags $extra"
    local started=$SECONDS
    say "daemon start: $(md5sum "$DAEMON" | cut -c1-8) ${transport_args[*]} $flags"
    local flag_arr=()
    read -r -a flag_arr <<< "$flags"
    "$PY" -u "$DAEMON" "${transport_args[@]}" "${flag_arr[@]}" --log-jsonl "$JSONL" 2>&1 | tee -a "$LOG"
    local rc=${PIPESTATUS[0]}
    say "daemon exit rc=$rc after $(( SECONDS - started )) s"
    if [ "$rc" = "3" ]; then
      # Transport switch requested (USB slcan hot-plug or AicbmTransport param change); restart immediately.
      backoff=1
    elif (( SECONDS - started > 60 )); then
      backoff=5
    else
      backoff=$(( backoff * 2 > 60 ? 60 : backoff * 2 ))
    fi
    sleep "$backoff"
  done
}

if [ "${1:-}" = "--supervise" ]; then
  supervise
  exit 0
fi

[ -e "$DISABLE" ] && exit 0
is_opted_in || exit 0
tmux has-session -t "=$SESSION" 2>/dev/null && exit 0
SELF=$(readlink -f "$0")
# tmux is already running openpilot's session, so pass every resolved path explicitly.
ENVS=""
for k in DAEMON PY TRANSPORT PORT SESSION PARAMS_DIR DISABLE DEBUG_FILE EXTRA_FLAGS_FILE LOG JSONL ARCHIVE SUPLOG KEEP FLAGS; do
  ENVS+="AICBM_$k=$(printf %q "${!k}") "
done
tmux new-session -d -s "$SESSION" "env $ENVS /bin/bash $(printf %q "$SELF") --supervise"
exit 0
