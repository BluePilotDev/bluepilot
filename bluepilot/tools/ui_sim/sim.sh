#!/usr/bin/env bash
# Onroad UI on a parked comma: stops openpilot, starts the UI alone the way a drive runs it, and replays a logged
# drive into it. Run on the device. See README.md beside this file.
#
#   sim.sh start <route> <first seg> <last seg> [replay.py options]   e.g. start <route> 2 4 --loop
#                            --bpview also sends the road video and opens BP view's driving link to the phone
#                            --phone-hotspot[=minutes] also takes the comma off Wi-Fi, as on the road, until it
#                            joins the phone's hotspot (default 15 minutes, then Wi-Fi is put back)
#   sim.sh restart-ui        after copying changed UI files over; the replay keeps going
#   sim.sh restart-replay <route> <first seg> <last seg> [replay options]   a new replay, the UI keeps running
#   sim.sh stats [seconds]   fps and CPU ms per frame, from uiDebug (default 60 s)
#   sim.sh stop              ends it and starts openpilot again
set -e

HERE="$(cd "$(dirname "$0")" && pwd)"
OP=/data/openpilot
PY=/usr/local/venv/bin/python
SESSION=uisim
WIFI=wlan0
PHONE_HOTSPOT_SAVED=/data/bluepilot-bluetooth/phone-hotspot
export PYTHONPATH="$OP"

start_ui() {
  tmux new-window -t "$SESSION" "bash '$HERE/sim.sh' _ui"
}

# a line in the Companion link log, which is only root's (0600), beside the comma's own notes
link_note() {
  sudo sh -c 'umask 077; echo "$(date -u +%FT%TZ) simulation: $1" >> /data/bluepilot-bluetooth/companion-link.log' _ "$1" || true
}

# Wi-Fi as before the simulation: NetworkManager may join saved networks on its own again. A network the comma is on
# stays up.
wifi_back() {
  sudo nmcli device set "$WIFI" autoconnect yes 2>/dev/null || true
}

case "$1" in
  start)
    shift
    offline=""
    args=()
    for arg in "$@"; do
      case "$arg" in
        --phone-hotspot) offline=15 ;;
        --phone-hotspot=*) offline="${arg#--phone-hotspot=}" ;;
        *) args+=("$arg") ;;
      esac
    done
    set -- "${args[@]}"
    if [ "$#" -lt 3 ]; then
      echo "usage: sim.sh start <route> <first seg> <last seg> [replay options]" >&2
      exit 1
    fi
    if [ -n "$offline" ]; then
      if ! [[ "$offline" =~ ^[0-9]+$ ]] || [ "$offline" -lt 1 ] || [ "$offline" -gt 120 ]; then
        echo "--phone-hotspot=<minutes>: 1 to 120" >&2
        exit 1
      fi
      case " $* " in *" --bpview "*) ;; *)
        echo "--phone-hotspot needs --bpview: without the driving link the phone never asks the comma to join" >&2
        exit 1
      esac
      if ! sudo test -f "$PHONE_HOTSPOT_SAVED"; then
        echo "no phone hotspot saved: in the Companion, Device > Phone hotspot, parked, first" >&2
        exit 1
      fi
    fi
    if [ "$(cat /data/params/d/IsOnroad 2>/dev/null)" = "1" ]; then
      echo "refusing: the device is onroad. Park and turn the car off first." >&2
      exit 1
    fi
    if tmux has-session -t "$SESSION" 2>/dev/null; then
      echo "already running: sim.sh stop first" >&2
      exit 1
    fi
    sudo systemctl stop comma
    # what hardwared does at ignition: offroad, the big cores are offline and the UI can't get onto core 5
    "$PY" -c "from openpilot.common.hardware import HARDWARE; HARDWARE.set_power_save(False)"
    # the app's cpuset: an ssh session is in the background one, which has only some of the cores
    /usr/comma/run_in_app_group.sh tmux new-session -d -s "$SESSION" "bash '$HERE/sim.sh' _ui"
    sleep 5  # the UI subscribes before the replay starts sending
    tmux new-window -t "$SESSION" "bash '$HERE/sim.sh' _replay $(printf '%q ' "$@")"
    echo "running. logs: /tmp/uisim_ui.log /tmp/uisim_replay.log"
    if [ -n "$offline" ]; then
      tmux new-window -t "$SESSION" "bash '$HERE/sim.sh' _offline $offline"
      echo "in 5 s the comma leaves Wi-Fi for up to $offline minutes, and this ssh session drops with it."
      echo "  joining: /data/bluepilot-bluetooth/companion-link.log; ssh again on the phone's hotspot, or when Wi-Fi is back"
    fi
    ;;
  restart-replay)
    shift
    if [ "$#" -lt 3 ]; then
      echo "usage: sim.sh restart-replay <route> <first seg> <last seg> [replay options]" >&2
      exit 1
    fi
    pkill -f "^$PY $HERE/replay.py" || true  # anchored, as in restart-ui
    sleep 1
    tmux new-window -t "$SESSION" "bash '$HERE/sim.sh' _replay $(printf '%q ' "$@")"
    ;;
  restart-ui)
    pkill -f "^$PY -m openpilot.selfdrive.ui.ui" || true  # anchored: unanchored, it matches the shell running it
    sleep 2
    start_ui
    ;;
  stats)
    "$PY" "$HERE/ui_stats.py" "${2:-60}"
    ;;
  stop)
    tmux kill-session -t "$SESSION" 2>/dev/null || true
    wifi_back
    # a --bpview replay marks the comma onroad; killed with the session, it may not have put that back
    "$PY" -c "from openpilot.common.params import Params; Params().put_bool('IsOffroad', True)" || true
    sudo systemctl start comma  # hardwared puts power saving back
    ;;
  _ui)
    cd "$OP"
    # shellcheck disable=SC1091
    source launch_env.sh
    exec "$PY" -m openpilot.selfdrive.ui.ui > /tmp/uisim_ui.log 2>&1
    ;;
  _offline)
    # as on the road: no Wi-Fi, and none joined on NetworkManager's own. Only an explicit activation (the comma's own
    # join in a drive's first minutes, or the phone's join request, op 11) brings Wi-Fi up. The timer, sim.sh stop or a reboot (NetworkManager doesn't keep this) puts it back.
    trap wifi_back EXIT
    sleep 5  # the ssh command that started this returns first
    link_note "off Wi-Fi for up to $2 minutes"
    sudo nmcli device disconnect "$WIFI" || true
    sleep $(( $2 * 60 ))
    link_note "Wi-Fi put back"
    ;;
  _replay)
    shift
    cd "$OP"
    exec "$PY" "$HERE/replay.py" "$@" > /tmp/uisim_replay.log 2>&1
    ;;
  *)
    sed -n '2,10p' "$0"
    exit 1
    ;;
esac
