#ifndef TELEMETRY_HANDLER_HPP
#define TELEMETRY_HANDLER_HPP

#include <rclcpp/rclcpp.hpp>
#include "can_msgs/msg/frame.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "ros_interfaces/msg/state.hpp"
#include "ros_interfaces/msg/detection.hpp"
#include "barka.h"
#include <mqtt/async_client.h>

// ros2 topics - matching rosbag topics
static constexpr auto ROS2_CAN_BUS_TOPIC = "/from_can_bus";
static constexpr auto ROS2_VESSEL_STATE_TOPIC = "/state";
static constexpr auto ROS2_OBSTACLES_TOPIC = "/fused_detection";
static constexpr auto ROS2_POSITION_TOPIC = "/gnss";
static constexpr auto ROS2_VELOCITY_TOPIC = "/filter/velocity";
static constexpr auto ROS2_HEADING_TOPIC = "/filter/quaternion";
static constexpr auto ROS2_ACCELERATION_TOPIC = "/imu/data";

// mqtt 
static constexpr auto MQTT_CLIENT_ID = "barka_telemetry_node";

// mqtt topics (base paths without hash prefix) - matching backend handlers
static constexpr auto MQTT_BATTERY_TOPIC_BASE = "/boat/battery";
static constexpr auto MQTT_POSITION_TOPIC_BASE = "/boat/position";
static constexpr auto MQTT_MODE_TOPIC_BASE = "/boat/mode";
static constexpr auto MQTT_OBSTACLE_TOPIC_BASE = "/boat/obstacle";
static constexpr auto MQTT_MISSION_TOPIC_BASE = "/boat/mission";
static constexpr auto MQTT_THRUSTERS_INPUT_TOPIC_BASE = "/boat/thrusters_input";
static constexpr auto MQTT_ACCELERATION_TOPIC_BASE = "/boat/acceleration"; 


class TelemetryHandler: public rclcpp::Node {

public:
    TelemetryHandler();

private:
    // Subscribers
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub;
    rclcpp::Subscription<ros_interfaces::msg::State>::SharedPtr state_sub;
    rclcpp::Subscription<ros_interfaces::msg::Detection>::SharedPtr obstacle_sub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr position_sub;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_sub;
    rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr heading_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr acceleration_sub;
    
    void InitializeROSSubscribers();
    void CanCallback(const can_msgs::msg::Frame::SharedPtr msg);
    void PublishMQTTMessage(const std::string& topic, const std::string& payload);
    void PublishBatteryData();
    std::string GetTopicWithHash(const std::string& base_topic);

    barka_bms_central_cell_voltages_t central_voltages;
    barka_bms_central_data_t central_data;
    barka_bms_slave_left_cell_voltages_t left_voltages;
    barka_bms_slave_left_data_t left_data;
    barka_bms_slave_right_cell_voltages_t right_voltages;
    barka_bms_slave_right_data_t right_data;
    
    float heading;
    float velocity;
    double current_latitude;
    double current_longitude;

    std::string topic_hash_;
    std::vector<std::string> mqtt_topics;
    mqtt::async_client mqtt_client;
    mqtt::connect_options mqtt_conn_opts;
};

#endif // TELEMETRY_HANDLER_HPP