#!/usr/bin/env bash
# Recreate the nested third-party repos under src/ at the exact upstream commit OB15 builds on,
# then apply OB15's local change (third_party_patches/<name>.patch) as one commit.
# Usage: scripts/fetch_deps.sh [name ...]   (no args: all)    Needs git and network access.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# name | path under src/ | upstream URL | upstream base commit | patch (or -)
DEPS=(
"bno055|bno055|https://github.com/flynneva/bno055.git|45e1ff16936101711260c9fda63fbad99376ce3b|bno055.patch"
"pinc_open_driver|pinc_open_driver|https://github.com/CNURobotics/pinc_open_driver.git|09fbd742157e7c1b95c2139870c4a4792d728a13|pinc_open_driver.patch"
"realsense-ros|realsense-ros|https://github.com/realsenseai/realsense-ros.git|6d87b071dcfef15f2a0407e1e78945256add70d0|realsense-ros.patch"
"ldlidar_stl_ros2|ldlidar_stl_ros2|https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git|bf668a89baf722a787dadc442860dcbf33a82f5a|ldlidar_stl_ros2.patch"
"SCServo_Linux|SCServo_Linux|https://github.com/adityakamath/SCServo_Linux.git|6724600239b8db15c51ec5cd77f9ef6b992f2c98|SCServo_Linux.patch"
"ros2_icm20948|archive/ros2_icm20948|https://github.com/norlab-ulaval/ros2_icm20948.git|5af0f48976623e2e1a5e8a1e65b659d8e5f513eb|ros2_icm20948.patch"
"m-explore-ros2|archive/m-explore-ros2|https://github.com/robo-friends/m-explore-ros2.git|326cf8a0b487c34246bb8f3326afbcd69576dc60|-"
)
want=("$@")
for row in "${DEPS[@]}"; do
  IFS='|' read -r name path url base patch <<<"$row"
  if [ ${#want[@]} -gt 0 ] && [[ ! " ${want[*]} " == *" $name "* ]]; then continue; fi
  dest="$ROOT/src/$path"
  if [ -e "$dest" ]; then echo "skip $name: $dest exists"; continue; fi
  echo "== $name  $url @ ${base:0:8}"
  mkdir -p "$(dirname "$dest")"
  git clone --quiet "$url" "$dest"
  git -C "$dest" checkout --quiet "$base"
  if [ "$patch" != "-" ]; then
    git -C "$dest" -c user.name=ob15 -c user.email=ob15@localhost am --quiet --keep-cr "$ROOT/third_party_patches/$patch"
  fi
  [ "$name" = "m-explore-ros2" ] && touch "$dest/COLCON_IGNORE"
done
echo done
