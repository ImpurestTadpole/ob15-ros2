#!/bin/bash
# AUTO + LEROBOT: the nav stack for missions (nav2 -> station dock -> LeRobot policy -> ...).
# LeRobot itself is started per policy step by `ros2 run ob15_mission mission_runner` (MISSIONS tab), which hands
# the arm buses and camera to lerobot-rollout and takes them back; nothing extra runs here.
source "$(dirname "$0")/_common.sh"
require_no_stack
[ "$REAL_GRIPPERS" = 1 ] && echo "[mode] note: --real-grippers has no effect here (grippers belong to the LeRobot rollout)"
[ -n "$ZONES_FILE" ] && echo "[mode] note: --zones-file is not used by ob15_mission (stations live in ~/ob15_missions/stations.yaml)"
if [ "$MAP_MODE" = slam ]; then
  echo "[mode] AUTO + LEROBOT: nav_bringup map_mode:=slam imu_type:=bno055"
  exec ros2 launch ob15_description nav_bringup.launch.py map_mode:=slam imu_type:=bno055 lidar_port:="$LIDAR_PORT"
fi
if [ -z "$MAP" ]; then echo "[mode] localize mode needs --map <map.yaml>"; exit 2; fi
ARGS=$(map_args "$MAP") || exit 2
echo "[mode] AUTO + LEROBOT: nav_bringup map_mode:=localize $ARGS imu_type:=bno055"
exec ros2 launch ob15_description nav_bringup.launch.py map_mode:=localize $ARGS imu_type:=bno055 lidar_port:="$LIDAR_PORT"
