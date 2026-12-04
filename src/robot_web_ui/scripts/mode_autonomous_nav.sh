#!/bin/bash
# AUTO NAV: Nav2 on a saved map (AMCL localize). Set the initial pose (2D Pose Estimate) before sending goals.
source "$(dirname "$0")/_common.sh"
require_no_stack
if [ -z "$MAP" ]; then echo "[mode] AUTO NAV needs --map <map.yaml> (pick one in the panel)"; exit 2; fi
ARGS=$(map_args "$MAP") || exit 2
echo "[mode] AUTO NAV: nav_bringup map_mode:=localize $ARGS imu_type:=bno055 lidar_port:=$LIDAR_PORT"
exec ros2 launch ob15_description nav_bringup.launch.py map_mode:=localize $ARGS imu_type:=bno055 lidar_port:="$LIDAR_PORT"
