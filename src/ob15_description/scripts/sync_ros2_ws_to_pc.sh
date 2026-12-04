#!/usr/bin/env bash
# Sync ros2_ws/src from Jetson to PC1 for RViz / dev builds.
#
# Usage:
#   ./sync_ros2_ws_to_pc.sh
#   PC1_HOST=<user>@<pc1-host> ./sync_ros2_ws_to_pc.sh
#
set -eo pipefail

PC1_HOST="${PC1_HOST:?set PC1_HOST=<user>@<pc1-host>}"
REMOTE_DIR="${REMOTE_DIR:-~/ros2_ws/src/}"

echo "Syncing ${HOME}/ros2_ws/src/ -> ${PC1_HOST}:${REMOTE_DIR}"
rsync -avz --progress \
  --exclude 'build/' \
  --exclude 'install/' \
  --exclude 'log/' \
  --delete \
  "${HOME}/ros2_ws/src/" "${PC1_HOST}:${REMOTE_DIR}"

echo ""
echo "On PC1 run (RViz + meshes only — no bno055 / Nav2 needed):"
echo "  source /opt/ros/humble/setup.bash"
echo "  cd ~/ros2_ws"
echo "  colcon build --packages-select bob_1 ob15_description --symlink-install"
echo "  source install/setup.bash"
echo "  export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0"
echo "  ros2 launch bob_1 rviz_slam.launch.py"
echo ""
echo "Full robot mesh check on PC1 (not on headless Jetson SSH):"
echo "  ros2 launch ob15_description display.launch.py use_mock_hardware:=true"
