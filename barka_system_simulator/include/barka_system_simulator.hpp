#ifndef BARKA_SYSTEM_SIMULATOR_HPP
#define BARKA_SYSTEM_SIMULATOR_HPP

#include <rclcpp/rclcpp.hpp>
#include "ros_interfaces/msg/state.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"

//TODO: Ros2 topics
// won't publish on /from_can_bus
// static constexpr auto ROS2_CAN_BUS_TOPIC = "/from_can_bus";
static constexpr auto ROS2_VESSEL_STATE_TOPIC = "/state";
static constexpr auto ROS2_OBSTACLES_TOPIC = "/obstacle";
static constexpr auto ROS2_POSITION_TOPIC = "/position";
static constexpr auto ROS2_VELOCITY_TOPIC = "/velocity";
static constexpr auto ROS2_WAYPOINT_TOPIC = "/waypoint";
// won't publish on camera
// static constexpr auto ROS2_CAMERA_TOPIC = "/camera";
static constexpr auto ROS2_HEADING_TOPIC = "/filter/euler";

class BarkaSystemSimulator: public rclcpp::Node {
public:
    BarkaSystemSimulator();

//TODO: ControlLoop publishing info on ros2 topics or directly to mqtt topics (if CAN bus messages)


    //publishers
    rclcpp::Publisher<ros_interfaces::msg::State>::SharedPtr state_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr obstacle_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr position_pub;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr waypoint_pub;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr heading_pub;


};  

#endif // BARKA_SYSTEM_SIMULATOR_HPP