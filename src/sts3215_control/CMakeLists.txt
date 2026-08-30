cmake_minimum_required(VERSION 3.10)
project(sts3215_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# -------------------------------------------------------------------
# Custom service interfaces
# -------------------------------------------------------------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetZeroOffset.srv"
  "srv/ScanBus.srv"
  DEPENDENCIES std_msgs
)
ament_export_dependencies(rosidl_default_runtime)

# -------------------------------------------------------------------
# SCServo_Linux static library (built in-tree)
# -------------------------------------------------------------------
set(SCSERVO_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../SCServo_Linux)

add_library(SCServo STATIC
  ${SCSERVO_SRC_DIR}/src/SMS_STS.cpp
  ${SCSERVO_SRC_DIR}/src/SCSerial.cpp
  ${SCSERVO_SRC_DIR}/src/SCS.cpp
  ${SCSERVO_SRC_DIR}/src/SCSCL.cpp
  ${SCSERVO_SRC_DIR}/src/HLSCL.cpp
)
target_include_directories(SCServo PUBLIC ${SCSERVO_SRC_DIR}/include)
set_target_properties(SCServo PROPERTIES POSITION_INDEPENDENT_CODE ON)

# -------------------------------------------------------------------
# sts3215_node
# -------------------------------------------------------------------
add_executable(sts3215_node src/sts3215_node.cpp)
target_include_directories(sts3215_node PRIVATE ${SCSERVO_SRC_DIR}/include)
target_link_libraries(sts3215_node SCServo)
ament_target_dependencies(sts3215_node
  rclcpp std_msgs std_srvs sensor_msgs geometry_msgs
  trajectory_msgs diagnostic_updater)

# Link generated service types
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(sts3215_node "${cpp_typesupport_target}")

# -------------------------------------------------------------------
# scan_motors utility
# -------------------------------------------------------------------
add_executable(scan_motors src/scan_motors.cpp)
target_include_directories(scan_motors PRIVATE ${SCSERVO_SRC_DIR}/include)
target_link_libraries(scan_motors SCServo)

# -------------------------------------------------------------------
# Install
# -------------------------------------------------------------------
install(TARGETS sts3215_node scan_motors
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rules
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/teleop_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
