cmake_minimum_required(VERSION 3.8)
project(skill_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RunPolicy.action"
)

ament_package()
