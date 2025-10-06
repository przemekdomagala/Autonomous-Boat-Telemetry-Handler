cmake_minimum_required(VERSION 3.5)
project(telemetry_handler C CXX)

# --- Standards ---
set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 14)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- ROS 2 dependencies ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(ros_interfaces REQUIRED)

# --- MQTT libraries ---
# Try to find Paho MQTT C++ library, fallback to manual linking
find_library(PAHO_MQTT_CPP_LIB paho-mqttpp3)
find_library(PAHO_MQTT_C_LIB paho-mqtt3as)

if(NOT PAHO_MQTT_CPP_LIB OR NOT PAHO_MQTT_C_LIB)
  message(FATAL_ERROR "Could not find Paho MQTT libraries. Please install them:
  sudo apt install libpaho-mqttpp3-dev libpaho-mqtt-dev")
endif()

message(STATUS "Found Paho MQTT C++ library: ${PAHO_MQTT_CPP_LIB}")
message(STATUS "Found Paho MQTT C library: ${PAHO_MQTT_C_LIB}")

# --- CAN-MSGS (DBC code) as a local library ---
add_library(can_msgs_lib
  ../can-msgs/src/barka.c
  # add other DBC-generated C files here if needed
)

target_include_directories(can_msgs_lib PUBLIC
  ../can-msgs/include
  ../can-msgs/src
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
  can_msgs
  ros_interfaces
)

target_include_directories(telemetry_handler_node PRIVATE
  include
)

# --- Link everything together ---
target_link_libraries(telemetry_handler_node
  can_msgs_lib
  ${PAHO_MQTT_CPP_LIB}
  ${PAHO_MQTT_C_LIB}
)

# --- Install target ---
install(TARGETS
  telemetry_handler_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
