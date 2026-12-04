cmake_minimum_required(VERSION 3.8)
project(ob15_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Status.msg"
  "msg/Position.msg"
  "msg/Positions.msg"
  "msg/TaskInfo.msg"
  "msg/Tasks.msg"
  "msg/Zones.msg"
  "srv/DoTask.srv"
  "srv/SavePosition.srv"
  "srv/SaveMap.srv"
  DEPENDENCIES builtin_interfaces
)

ament_package()
