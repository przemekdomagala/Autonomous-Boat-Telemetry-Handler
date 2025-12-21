#ifndef BARKA_SYSTEM_SIMULATOR_HPP
#define BARKA_SYSTEM_SIMULATOR_HPP

#include <rclcpp/rclcpp.hpp>
#include <random>
#include "ros_interfaces/msg/state.hpp"
#include "ros_interfaces/msg/detection.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "can_msgs/msg/frame.hpp"
#include "barka.h"


// ROS2 topics - matching rosbag topics
static constexpr auto ROS2_CAN_BUS_TOPIC = "/from_can_bus";
static constexpr auto ROS2_VESSEL_STATE_TOPIC = "/state";
static constexpr auto ROS2_OBSTACLES_TOPIC = "/fused_detection";
static constexpr auto ROS2_POSITION_TOPIC = "/gnss";
static constexpr auto ROS2_VELOCITY_TOPIC = "/filter/velocity";
static constexpr auto ROS2_HEADING_TOPIC = "/filter/quaternion";
static constexpr auto ROS2_IMU_TOPIC = "/imu/data";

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
    ros_interfaces::msg::Detection GenerateObstacleMessage();
    sensor_msgs::msg::NavSatFix GeneratePositionMessage();
    geometry_msgs::msg::Vector3Stamped GenerateVelocityMessage();
    geometry_msgs::msg::QuaternionStamped GenerateHeadingMessage();
    sensor_msgs::msg::Imu GenerateImuMessage();
    
    // CAN message generation functions
    can_msgs::msg::Frame GenerateVesselOpModeMessage();
    can_msgs::msg::Frame GenerateBMSCentralCellVoltagesMessage();
    can_msgs::msg::Frame GenerateBMSCentralDataMessage();
    can_msgs::msg::Frame GenerateBMSSlaveLeftCellVoltagesMessage();
    can_msgs::msg::Frame GenerateBMSSlaveLeftDataMessage();
    can_msgs::msg::Frame GenerateBMSSlaveRightCellVoltagesMessage();
    can_msgs::msg::Frame GenerateBMSSlaveRightDataMessage();
    can_msgs::msg::Frame GenerateMotorSpeedMessage();
    can_msgs::msg::Frame GenerateIMUAccelMessage();

    //publishers
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub;
    rclcpp::Publisher<ros_interfaces::msg::State>::SharedPtr state_pub;
    rclcpp::Publisher<ros_interfaces::msg::Detection>::SharedPtr obstacle_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr position_pub;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_pub;
    rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr heading_pub;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
    
    rclcpp::TimerBase::SharedPtr timer_;
    
    // Random number generation
    std::random_device rd_;
    std::mt19937 gen_;
    
    // Simulated boat state
    double current_lat_;
    double current_lon_;
    double current_heading_;
    double current_speed_;
    
    // Battery state for CAN messages
    uint8_t current_mode_;
    
    // Parameter for real data mode
    bool real_data_mode_;
};  

#endif // BARKA_SYSTEM_SIMULATOR_HPP