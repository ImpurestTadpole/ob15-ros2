#!/bin/bash
# TELEOP: drivers + sensors + safety, no Nav2. Drive from the panel's DRIVE tab (dead-man, capped).
source "$(dirname "$0")/_common.sh"
require_no_stack
echo "[mode] TELEOP: nav_bringup launch_navigation:=false imu_type:=bno055 lidar_port:=$LIDAR_PORT"
exec ros2 launch ob15_description nav_bringup.launch.py launch_navigation:=false imu_type:=bno055 lidar_port:="$LIDAR_PORT"
