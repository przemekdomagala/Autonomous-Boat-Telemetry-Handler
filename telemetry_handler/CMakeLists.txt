cmake_minimum_required(VERSION 3.5)
project(telemetry_handler)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14 (Foxy/Galactic). For Humble+ or Iron, use 17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(ros_interfaces REQUIRED)

include_directories(include)

# Executable
add_executable(telemetry_handler_node
  src/telemetry_handler.cpp
  src/node.cpp
)

ament_target_dependencies(telemetry_handler_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  can_msgs
  ros_interfaces
)

# Install target
install(TARGETS
  telemetry_handler_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
