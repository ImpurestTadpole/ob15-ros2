cmake_minimum_required(VERSION 3.8...3.22)
project(ob15_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY behavior_trees config launch meshes urdf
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
    scripts/go_to_zone_node.py
    scripts/go_to.py
    scripts/setup_udev.sh
    scripts/auto_map_wander.py
    scripts/xbox_teleop_node.py
    scripts/check_stack.py
    scripts/cloud_self_filter.py
    scripts/selftest_core.py
  DESTINATION lib/${PROJECT_NAME}
)

# Same CLI without the .py, so it reads naturally: ros2 run ob15_description go_to kitchen
install(
  PROGRAMS scripts/go_to.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME go_to
)

# ros2 run ob15_description selftest   (read-only checks; --motion ... for the guided tests: see the file's docstring)
install(
  PROGRAMS scripts/selftest.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME selftest
)

ament_package()
