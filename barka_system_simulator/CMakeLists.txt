cmake_minimum_required(VERSION 3.5)
project(barka_system_simulator C CXX)

# --- Standards ---
set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 14)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(can_msgs REQUIRED)

add_executable(barka_system_simulator_node
  src/barka_system_simulator.cpp
  src/node.cpp
  ../can-msgs/src/barka.c
)

ament_target_dependencies(barka_system_simulator_node
  rclcpp
  ros_interfaces
  sensor_msgs
  geometry_msgs
  std_msgs
  can_msgs)

target_include_directories(barka_system_simulator_node PRIVATE
  include
  ../can-msgs/src
)

install(TARGETS
  barka_system_simulator_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
