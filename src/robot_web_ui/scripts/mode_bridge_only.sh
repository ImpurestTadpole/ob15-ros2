#!/bin/bash
# BRIDGE ONLY (aux): the robot_lerobot_bridge on top of an already-running stack.
source "$(dirname "$0")/_common.sh"
if ! pgrep -f "^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch ob15_description " >/dev/null; then
  echo "[mode] BRIDGE ONLY needs a running stack (start SCAN, AUTO NAV or AUTO + LEROBOT first)"; exit 2
fi
echo "[mode] BRIDGE ONLY: ros2 launch robot_lerobot_bridge bridge.launch.py"
exec ros2 launch robot_lerobot_bridge bridge.launch.py
