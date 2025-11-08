#ifndef BARKA_SYSTEM_SIMULATOR_HPP
#define BARKA_SYSTEM_SIMULATOR_HPP

#include <rclcpp/rclcpp.hpp>
#include <random>
#include "ros_interfaces/msg/state.hpp"
#include "ros_interfaces/msg/vector_of_detections.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"



// ROS2 topics, maybe will add publishing on /from_can_bus later
// static constexpr auto ROS2_CAN_BUS_TOPIC = "/from_can_bus";
static constexpr auto ROS2_VESSEL_STATE_TOPIC = "/state";
static constexpr auto ROS2_OBSTACLES_TOPIC = "/obstacle";
static constexpr auto ROS2_POSITION_TOPIC = "/position";
static constexpr auto ROS2_VELOCITY_TOPIC = "/velocity";
static constexpr auto ROS2_WAYPOINT_TOPIC = "/waypoint";
// camera will be published from rosbags for testing purposes
// static constexpr auto ROS2_CAMERA_TOPIC = "/camera";
static constexpr auto ROS2_HEADING_TOPIC = "/filter/euler";

class BarkaSystemSimulator: public rclcpp::Node {
public:
    BarkaSystemSimulator();

private:
    void InitializePublishers();
    void ControlLoop();
    
    // Helper functions for generating random data
    double GetRandomDouble(double min, double max);
    int GetRandomInt(int min, int max);
    
    // Message generation functions
    ros_interfaces::msg::State GenerateStateMessage();
    sensor_msgs::msg::NavSatFix GenerateObstacleMessage();
    sensor_msgs::msg::NavSatFix GeneratePositionMessage();
    geometry_msgs::msg::Vector3Stamped GenerateVelocityMessage();
    sensor_msgs::msg::NavSatFix GenerateWaypointMessage();
    geometry_msgs::msg::Vector3Stamped GenerateHeadingMessage();

    //publishers
    rclcpp::Publisher<ros_interfaces::msg::State>::SharedPtr state_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr obstacle_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr position_pub;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr waypoint_pub;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr heading_pub;
    
    rclcpp::TimerBase::SharedPtr timer_;
    
    // Random number generation
    std::random_device rd_;
    std::mt19937 gen_;
    
    // Simulated boat state
    double current_lat_;
    double current_lon_;
    double current_heading_;
    double current_speed_;
};  

#endif // BARKA_SYSTEM_SIMULATOR_HPP