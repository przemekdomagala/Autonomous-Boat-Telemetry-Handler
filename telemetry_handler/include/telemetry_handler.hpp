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

// ros2 topics
static constexpr auto ROS2_CAN_BUS_TOPIC = "/from_can_bus";
static constexpr auto ROS2_VESSEL_STATE_TOPIC = "barka-telemetry/state";
static constexpr auto ROS2_OBSTACLES_TOPIC = "barka-telemetry/obstacle";
static constexpr auto ROS2_POSITION_TOPIC = "barka-telemetry/position";
static constexpr auto ROS2_VELOCITY_TOPIC = "barka-telemetry/velocity";
static constexpr auto ROS2_WAYPOINT_TOPIC = "barka-telemetry/waypoint";
static constexpr auto ROS2_CAMERA_TOPIC = "barka-telemetry/camera";

// mqtt configuration
static constexpr auto MQTT_SERVER_ADDRESS = "";
static constexpr auto MQTT_CLIENT_ID = "";

// mqtt topics
static constexpr auto MQTT_BATTERY_LEFT_TOPIC = "telemetry/barka/battery_left";
static constexpr auto MQTT_BATTERY_RIGHT_TOPIC = "telemetry/barka/battery_right";
static constexpr auto MQTT_BATTERY_CENTRAL_TOPIC = "telemetry/barka/battery_central";
static constexpr auto MQTT_POSITION_TOPIC = "telemetry/barka/position";
static constexpr auto MQTT_VELOCITY_TOPIC = "telemetry/barka/velocity";
static constexpr auto MQTT_POWER_CONSUMPTION_TOPIC = "telemetry/barka/power_consumption";
static constexpr auto MQTT_BOAT_MODE_TOPIC = "telemetry/barka/boat_mode";
static constexpr auto MQTT_OBSTACLE_POS_TOPIC = "telemetry/barka/obstacle_pos";
static constexpr auto MQTT_WAYPOINT_TOPIC = "telemetry/barka/waypoint";
static constexpr auto MQTT_BOAT_STATE_TOPIC = "telemetry/barka/boat_state"; 


class TelemetryHandler: public rclcpp::Node {

public:
    TelemetryHandler();
    void ControlLoop();

private:
    // Subscribers
    /*
    can sub
    state sub
    obstacles sub
    position sub
    velocity sub
    waypoint sub
    camera sub
    */
    //TODO: replace comments with real ros2 subscribers
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub;
    rclcpp::Subscription<ros_interfaces::msg::State>::SharedPtr state_sub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr obstacle_sub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr position_sub;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_sub;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr waypoints_sub;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub;
    
    void InitializeROSSubscribers();
    void CanCallback(const can_msgs::msg::Frame::SharedPtr msg);

    std::vector<std::string> mqtt_topics;

    barka_bms_central_cell_voltages_t central_voltages;
    barka_bms_central_data_t central_data;
    barka_bms_slave_left_cell_voltages_t left_voltages;
    barka_bms_slave_left_data_t left_data;
    barka_bms_slave_right_cell_voltages_t right_voltages;
    barka_bms_slave_right_data_t right_data;
};

#endif // TELEMETRY_HANDLER_HPP