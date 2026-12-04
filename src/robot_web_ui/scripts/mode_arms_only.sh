#!/bin/bash
# ARMS ONLY: MoveIt on the live arm feedback (no base, no Nav2). Desk testing.
source "$(dirname "$0")/_common.sh"
require_no_stack
[ "$REAL_GRIPPERS" = 1 ] && echo "[mode] note: --real-grippers is not wired in moveit_live; grippers stay as configured"
echo "[mode] ARMS ONLY: ros2 launch ob15_moveit_config moveit_live.launch.py"
exec ros2 launch ob15_moveit_config moveit_live.launch.py
