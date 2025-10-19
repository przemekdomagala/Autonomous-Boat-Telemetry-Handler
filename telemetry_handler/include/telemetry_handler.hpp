#ifndef TELEMETRY_HANDLER_HPP
#define TELEMETRY_HANDLER_HPP

#include <rclcpp/rclcpp.hpp>
#include "can_msgs/msg/frame.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "ros_interfaces/msg/state.hpp"
#include "barka.h"
#include <mqtt/async_client.h>

// ros2 topics
//TODO: change topics to the correct ones
static constexpr auto ROS2_CAN_BUS_TOPIC = "/from_can_bus";
static constexpr auto ROS2_VESSEL_STATE_TOPIC = "/state";
static constexpr auto ROS2_OBSTACLES_TOPIC = "/obstacle";
static constexpr auto ROS2_POSITION_TOPIC = "/position";
static constexpr auto ROS2_VELOCITY_TOPIC = "/velocity";
static constexpr auto ROS2_WAYPOINT_TOPIC = "/waypoint";
static constexpr auto ROS2_CAMERA_TOPIC = "/camera";
static constexpr auto ROS2_HEADING_TOPIC = "/filter/euler";

// mqtt configuration
static constexpr auto MQTT_SERVER_ADDRESS = "tcp://broker.hivemq.com";
static constexpr auto MQTT_CLIENT_ID = "barka_telemetry_node";

// mqtt topics (base paths without hash prefix)
static constexpr auto MQTT_BATTERY_LEFT_TOPIC_BASE = "telemetry/barka/battery_left";
static constexpr auto MQTT_BATTERY_RIGHT_TOPIC_BASE = "telemetry/barka/battery_right";
static constexpr auto MQTT_BATTERY_CENTRAL_TOPIC_BASE = "telemetry/barka/battery_central";
static constexpr auto MQTT_POSITION_TOPIC_BASE = "telemetry/barka/position";
static constexpr auto MQTT_VELOCITY_TOPIC_BASE = "telemetry/barka/velocity";
static constexpr auto MQTT_POWER_CONSUMPTION_TOPIC_BASE = "telemetry/barka/power_consumption";
static constexpr auto MQTT_BOAT_MODE_TOPIC_BASE = "telemetry/barka/boat_mode";
static constexpr auto MQTT_OBSTACLE_POS_TOPIC_BASE = "telemetry/barka/obstacle_pos";
static constexpr auto MQTT_WAYPOINT_TOPIC_BASE = "telemetry/barka/waypoint";
static constexpr auto MQTT_BOAT_STATE_TOPIC_BASE = "telemetry/barka/boat_state"; 


class TelemetryHandler: public rclcpp::Node {

public:
    TelemetryHandler();

private:
    // Subscribers
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub;
    rclcpp::Subscription<ros_interfaces::msg::State>::SharedPtr state_sub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr obstacle_sub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr position_sub;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_sub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr waypoints_sub;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr heading_sub;
    
    void InitializeROSSubscribers();
    void CanCallback(const can_msgs::msg::Frame::SharedPtr msg);
    void PublishMQTTMessage(const std::string& topic, const std::string& payload);
    void ControlLoop();
    std::string GetTopicWithHash(const std::string& base_topic);

    barka_bms_central_cell_voltages_t central_voltages;
    barka_bms_central_data_t central_data;
    barka_bms_slave_left_cell_voltages_t left_voltages;
    barka_bms_slave_left_data_t left_data;
    barka_bms_slave_right_cell_voltages_t right_voltages;
    barka_bms_slave_right_data_t right_data;
    
    float heading;
    float power_consumption_left;
    float power_consumption_right;
    float power_consumption_central;

    std::string topic_hash_;
    std::vector<std::string> mqtt_topics;
    mqtt::async_client mqtt_client;
    mqtt::connect_options mqtt_conn_opts;
};

#endif // TELEMETRY_HANDLER_HPP