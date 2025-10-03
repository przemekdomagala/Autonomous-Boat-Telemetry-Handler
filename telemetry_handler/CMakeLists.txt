cmake_minimum_required(VERSION 3.5)
project(telemetry_handler C CXX)

# Standards
set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 14)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(can_msgs REQUIRED)       # <-- ROS 2 message package
find_package(ros_interfaces REQUIRED)

# --- CAN-MSGS (DBC code) as a local library ---
add_library(can_msgs_lib
  ../can-msgs/src/barka.c
  # add all other dbc-generated .c files here
)

target_include_directories(can_msgs_lib PUBLIC
  ../can-msgs/include    # if headers live here
  ../can-msgs/src        # if generated headers are in src
)

# --- Executable ---
add_executable(telemetry_handler_node
  src/telemetry_handler.cpp
  src/node.cpp
)

ament_target_dependencies(telemetry_handler_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  can_msgs          # <-- ROS 2 msgs
  ros_interfaces
)

target_include_directories(telemetry_handler_node PRIVATE
  include
)

target_link_libraries(telemetry_handler_node
  can_msgs_lib      # <-- local DBC code
)

# --- Install ---
install(TARGETS
  telemetry_handler_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
