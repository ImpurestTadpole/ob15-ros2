#!/bin/bash
# Shared helpers for the robot_web_ui mode scripts (installed to share/robot_web_ui/scripts).
# Every stack mode runs one `ros2 launch` in the foreground; the panel kills the whole process group on STOP.
# (no "set -u": /opt/ros/humble/setup.bash reads unset variables)
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

LIDAR_PORT=/dev/ttyTHS1; MAP=""; MAP_MODE=localize; THREE_D=0; REAL_GRIPPERS=0; ZONES_FILE=""
while [ $# -gt 0 ]; do
  case "$1" in
    --lidar-port)    LIDAR_PORT="$2"; shift 2 ;;
    --map)           MAP="$2"; shift 2 ;;
    --map-mode)      MAP_MODE="$2"; shift 2 ;;
    --zones-file)    ZONES_FILE="$2"; shift 2 ;;
    --3d)            THREE_D=1; shift ;;
    --real-grippers) REAL_GRIPPERS=1; shift ;;
    *) echo "[mode] ignoring unknown argument: $1"; shift ;;
  esac
done

# Two bringups fight over the serial ports and the camera: refuse if one is already up
# (e.g. started from a terminal with ~/ob15_ros_checks/start_nav.sh).
require_no_stack() {
  local others
  others=$(pgrep -f "^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch (ob15_description|ob15_moveit_config) " | grep -v "^$$\$" || true)
  if [ -n "$others" ]; then
    echo "[mode] REFUSED: a robot stack is already running (pid(s): $(echo $others | tr '\n' ' '))."
    echo "[mode] Stop it first (STOP in this panel, or kill -INT the launch's process group), then start this mode."
    exit 3
  fi
}

# nav_bringup map arguments for a localize-mode map (robot_zones' apartment map keeps its masks/static map)
map_args() {
  local m="$1"
  if [ -z "$m" ]; then echo ""; return; fi
  if [ ! -f "$m" ]; then echo "[mode] map not found: $m" >&2; exit 2; fi
  case "$m" in
    */robot_zones/*apartment*) echo "map:=$m" ;;
    *) echo "map:=$m static_map:=none use_costmap_filters:=false" ;;
  esac
}
