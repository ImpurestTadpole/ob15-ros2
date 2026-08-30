#!/usr/bin/env bash
# Verify LD06 LiDAR and BNO055 IMU before full nav bringup.
set -eo pipefail

# ROS setup.bash references unset vars; do not use 'set -u' until after sourcing.
set +u
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${HOME}/ros2_ws/install/setup.bash"
set -u

LIDAR_PORT="${LIDAR_PORT:-/dev/ttyTHS1}"
BNO055_PARAMS="${BNO055_PARAMS:-$(ros2 pkg prefix ob15_description 2>/dev/null)/share/ob15_description/config/bno055_params.yaml}"
if [[ ! -f "${BNO055_PARAMS}" ]]; then
  BNO055_PARAMS="${HOME}/ros2_ws/src/ob15_description/config/bno055_params.yaml"
fi
TIMEOUT_SEC="${TIMEOUT_SEC:-8}"

echo "=== Serial / I2C devices ==="
ls -l /dev/ttyACM* /dev/ttyTHS* /dev/ttyUSB* 2>/dev/null || true
echo ""
echo "I2C bus 7 (BNO055 default on OB15 config):"
if command -v i2cdetect >/dev/null; then
  i2cdetect -y 7 2>/dev/null || sudo i2cdetect -y 7 2>/dev/null || echo "  (need i2c group or sudo)"
else
  echo "  install: sudo apt install -y i2c-tools python3-smbus"
fi

echo ""
echo "=== LD06 on ${LIDAR_PORT} ==="
ros2 run ldlidar_stl_ros2 ldlidar_stl_ros2_node --ros-args \
  -p product_name:=LDLiDAR_LD06 \
  -p topic_name:=scan \
  -p port_name:="${LIDAR_PORT}" \
  -p port_baudrate:=230400 \
  -p frame_id:=lidar_Link \
  -p laser_scan_dir:=true &
LIDAR_PID=$!
sleep 3
if timeout 5 ros2 topic hz /scan --window 3 2>/dev/null | grep -q "average rate"; then
  echo "LD06: OK (/scan publishing)"
else
  echo "LD06: FAIL — try: LIDAR_PORT=/dev/ttyUSB0 $0"
fi
kill "${LIDAR_PID}" 2>/dev/null || true
wait "${LIDAR_PID}" 2>/dev/null || true

echo ""
echo "=== BNO055 I2C (params=${BNO055_PARAMS}) ==="
if ! python3 -c "import smbus" 2>/dev/null; then
  echo "  WARNING: python3-smbus missing — sudo apt install -y python3-smbus"
fi
ros2 run bno055 bno055 --ros-args --params-file "${BNO055_PARAMS}" &
IMU_PID=$!
sleep 4
BNO055_OK=0
if timeout 6 ros2 topic echo /bno055/imu --once 2>/dev/null | grep -q "orientation:"; then
  echo "BNO055: OK (/bno055/imu has orientation)"
  BNO055_OK=1
else
  echo "BNO055: FAIL — check i2cdetect -y 7 for 0x28; or UART:"
  echo "  BNO055_PARAMS=\$(ros2 pkg prefix ob15_description)/share/ob15_description/config/bno055_uart.yaml $0"
fi
echo "Calibration (sys gyro accel mag, target 3 when calibrated):"
timeout 3 ros2 topic echo /bno055/calib_status --once 2>/dev/null || echo "  (no calib_status yet)"
if [[ "${BNO055_OK}" -eq 1 ]]; then
  timeout 4 ros2 topic hz /bno055/imu --window 3 2>/dev/null | head -3 || true
fi
kill "${IMU_PID}" 2>/dev/null || true
wait "${IMU_PID}" 2>/dev/null || true

echo ""
echo "Done. Full stack:"
echo "  ros2 launch ob15_description nav_bringup.launch.py lidar_port:=${LIDAR_PORT}"
