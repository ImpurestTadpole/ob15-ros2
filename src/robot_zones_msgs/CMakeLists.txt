cmake_minimum_required(VERSION 3.8)
project(robot_zones_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GetZone.srv"
  "srv/GetZoneAt.srv"
)

ament_package()
