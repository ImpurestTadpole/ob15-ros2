cmake_minimum_required(VERSION 3.10)
project(bob_1)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  launch
  config
  meshes
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  SETUP.md
  RUNNING.md
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/kiwi_drive_node.py
  scripts/holonomic_teleop_key.py
  scripts/calibrate_wheel_radius.py
  scripts/nav2_follow_waypoints.py
  scripts/initial_pose_robot_time_bridge.py
  scripts/rtabmap_map_keepalive.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
