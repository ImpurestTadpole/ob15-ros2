#!/usr/bin/env bash
# driver.sh — curl-based harness for robot_web_ui, the stdlib HTTP control
# panel in this package. Lets an agent launch the server and drive its API
# (and, if a Chrome-automation tool is connected, its page) without any
# ROS2 build step.
#
# Usage:
#   driver.sh start [port] [scripts-dir] [maps-dir]   # launch server in bg, print PID
#   driver.sh screenshot [port] [out.png]              # headless Chrome screenshot
#   driver.sh modes [port]                              # GET /api/modes
#   driver.sh status [port]                              # GET /api/status
#   driver.sh start-mode <mode-id> [port] [json-fields]  # POST /api/start
#   driver.sh logs <mode-id> [port]                      # GET /api/logs/<mode-id>
#   driver.sh stop-all [port]                            # POST /api/stop_all
#   driver.sh estop [port]                               # POST /api/estop {state:true}
#   driver.sh stop [port]                                # kill the server started by `start`
#
# Example end-to-end session:
#   ./driver.sh start 8099
#   ./driver.sh screenshot 8099 /tmp/webui.png
#   ./driver.sh start-mode bridge_only 8099
#   sleep 2 && ./driver.sh logs bridge_only 8099
#   ./driver.sh stop-all 8099
#   ./driver.sh stop 8099

set -euo pipefail
cmd="${1:-}"; shift || true

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$SCRIPT_DIR/../../../robot_web_ui"   # resolves to <unit>/robot_web_ui, which contains server.py directly

case "$cmd" in
  start)
    port="${1:-8099}"; scripts_dir="${2:-$HOME/ros2_ws/scripts}"; maps_dir="${3:-$HOME/ros_maps}"
    python3 "$PKG_DIR/server.py" --port "$port" --scripts-dir "$scripts_dir" --maps-dir "$maps_dir" \
      > "/tmp/robot_web_ui_${port}.log" 2>&1 &
    echo $! > "/tmp/robot_web_ui_driver_${port}.pid"
    sleep 1
    echo "started pid=$(cat "/tmp/robot_web_ui_driver_${port}.pid") log=/tmp/robot_web_ui_${port}.log"
    curl -sf "http://localhost:${port}/api/modes" > /dev/null && echo "OK: server responding on :${port}"
    ;;
  stop)
    port="${1:-8099}"
    pidfile="/tmp/robot_web_ui_driver_${port}.pid"
    [ -f "$pidfile" ] && kill "$(cat "$pidfile")" 2>/dev/null && rm -f "$pidfile" && echo "stopped :${port}" || echo "no pidfile for :${port}"
    ;;
  screenshot)
    port="${1:-8099}"; out="${2:-/tmp/robot_web_ui_${port}.png}"
    google-chrome --headless --disable-gpu --no-sandbox --window-size=1280,900 \
      --screenshot="$out" "http://localhost:${port}" >/dev/null 2>&1
    echo "wrote $out"
    ;;
  modes)
    curl -s "http://localhost:${1:-8099}/api/modes"
    ;;
  status)
    curl -s "http://localhost:${1:-8099}/api/status"
    ;;
  start-mode)
    mode="$1"; port="${2:-8099}"; fields="${3:-{}}"
    curl -s -X POST "http://localhost:${port}/api/start" -H 'Content-Type: application/json' \
      -d "{\"mode\":\"${mode}\",\"fields\":${fields}}"
    ;;
  logs)
    mode="$1"; port="${2:-8099}"
    curl -s "http://localhost:${port}/api/logs/${mode}?tail=50"
    ;;
  stop-all)
    curl -s -X POST "http://localhost:${1:-8099}/api/stop_all"
    ;;
  estop)
    curl -s -X POST "http://localhost:${1:-8099}/api/estop" -H 'Content-Type: application/json' -d '{"state":true}'
    ;;
  *)
    echo "usage: driver.sh {start|stop|screenshot|modes|status|start-mode|logs|stop-all|estop} [args...]" >&2
    exit 1
    ;;
esac
