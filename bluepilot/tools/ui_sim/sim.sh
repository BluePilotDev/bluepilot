#!/usr/bin/env bash
# Onroad UI on a parked comma: stops openpilot, starts the UI alone the way a drive runs it, and replays a logged
# drive into it. Run on the device. See README.md beside this file.
#
#   sim.sh start <route> <first seg> <last seg> [replay.py options]   e.g. start <route> 2 4 --loop
#                            --bpview also sends the road video and opens BP view's driving link to the phone
#   sim.sh restart-ui        after copying changed UI files over; the replay keeps going
#   sim.sh restart-replay <route> <first seg> <last seg> [replay options]   a new replay, the UI keeps running
#   sim.sh stats [seconds]   fps and CPU ms per frame, from uiDebug (default 60 s)
#   sim.sh stop              ends it and starts openpilot again
set -e

HERE="$(cd "$(dirname "$0")" && pwd)"
OP=/data/openpilot
PY=/usr/local/venv/bin/python
SESSION=uisim
export PYTHONPATH="$OP"

start_ui() {
  tmux new-window -t "$SESSION" "bash '$HERE/sim.sh' _ui"
}

case "$1" in
  start)
    shift
    if [ "$#" -lt 3 ]; then
      echo "usage: sim.sh start <route> <first seg> <last seg> [replay options]" >&2
      exit 1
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
