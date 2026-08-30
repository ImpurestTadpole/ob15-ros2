cmake_minimum_required(VERSION 3.8...3.22)
project(ob15_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/ob15_kiwi_drive_node.py
    scripts/setup_robot.sh
    scripts/verify_sensors.sh
    scripts/sync_ros2_ws_to_pc.sh
    scripts/rtabmap_map_keepalive.py
    scripts/initial_pose_robot_time_bridge.py
    scripts/head_scan_on_recovery.py
    scripts/mast_flex_monitor.py
    scripts/go_home_node.py
    scripts/setup_udev.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
