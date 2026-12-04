#!/bin/bash
# SCAN: build a new map (slam_toolbox 2D, or RTAB-Map 3D with --3d). Save it from the SYSTEM tab or with
# ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: $HOME/maps/<name>}}"
source "$(dirname "$0")/_common.sh"
require_no_stack
EXTRA=""
[ "$THREE_D" = 1 ] && EXTRA="use_rtabmap:=true"
echo "[mode] SCAN: nav_bringup map_mode:=slam imu_type:=bno055 lidar_port:=$LIDAR_PORT $EXTRA"
exec ros2 launch ob15_description nav_bringup.launch.py map_mode:=slam imu_type:=bno055 lidar_port:="$LIDAR_PORT" $EXTRA
