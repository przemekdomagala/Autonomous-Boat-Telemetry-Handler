cmake_minimum_required(VERSION 3.5)
project(telemetry_handler C CXX)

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

# Find Eclipse Paho MQTT C++ library
find_package(PahoMqttCpp REQUIRED)

add_executable(telemetry_handler_node
  src/telemetry_handler.cpp
  src/node.cpp
  ../can-msgs/src/barka.c
)

ament_target_dependencies(telemetry_handler_node
  rclcpp
  ros_interfaces
  sensor_msgs
  geometry_msgs
  std_msgs
  can_msgs)

target_include_directories(telemetry_handler_node PRIVATE
  include
  ../can-msgs/src
)

target_link_libraries(telemetry_handler_node
  PahoMqttCpp::paho-mqttpp3
)

install(TARGETS
  telemetry_handler_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
