#include "telemetry_handler.hpp"

TelemetryHandler::TelemetryHandler(): Node("telemetry_handler") {
    mqtt_topics = {
        MQTT_BATTERY_LEFT_TOPIC,
        MQTT_BATTERY_RIGHT_TOPIC,
        MQTT_BATTERY_CENTRAL_TOPIC,
        MQTT_POSITION_TOPIC,
        MQTT_VELOCITY_TOPIC,
        MQTT_POWER_CONSUMPTION_TOPIC,
        MQTT_BOAT_MODE_TOPIC,
        MQTT_OBSTACLE_POS_TOPIC,
        MQTT_WAYPOINT_TOPIC,
        MQTT_BOAT_STATE_TOPIC
    };
}

void TelemetryHandler::InitializeROSSubscribers(){
    can_sub = this->create_subscription<can_msgs::msg::Frame>(
        ROS2_CAN_BUS_TOPIC, 10, [](const can_msgs::msg::Frame::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "I heard: '%d'", msg->id);
        });

    state_sub = this->create_subscription<ros_interfaces::msg::State>(
        ROS2_VESSEL_STATE_TOPIC, 10, [](const ros_interfaces::msg::State::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Current mission: %s", msg->mission.c_str());
        });

    obstacle_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        ROS2_OBSTACLES_TOPIC, 10, [](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Lat: '%f', Lon: '%f'", msg->latitude, msg->longitude);
        });

    position_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        ROS2_POSITION_TOPIC, 10, [](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Lat: '%f', Lon: '%f'", msg->latitude, msg->longitude);
        });

    velocity_sub = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
        ROS2_VELOCITY_TOPIC, 10, [](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "velocity x: '%f', y: '%f', z: '%f'", msg->vector.x, msg->vector.y, msg->vector.z);
        });

    waypoints_sub = this->create_subscription<geometry_msgs::msg::Point>(
        ROS2_WAYPOINT_TOPIC, 10, [](const geometry_msgs::msg::Point::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "New waypoint x: '%f', y: '%f', z: '%f'", msg->x, msg->y, msg->z);
        });

    camera_sub = this->create_subscription<sensor_msgs::msg::Image>(
        ROS2_CAMERA_TOPIC, 10, [](const sensor_msgs::msg::Image::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "New image received with height: '%d' and width: '%d'", msg->height, msg->width);
        });
}

void TelemetryHandler::ControlLoop(){
    
}