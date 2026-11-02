cmake_minimum_required(VERSION 3.8...3.22)
project(ob15_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/ob15_trajectory_controller.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
