#include <barka_system_simulator.hpp>
#include <cmath>

BarkaSystemSimulator::BarkaSystemSimulator() 
    : Node("barka_system_simulator"),
      gen_(rd_()),
      current_lat_(54.372158),  // Starting position (e.g., Gdansk, Poland)
      current_lon_(18.638306),
      current_heading_(0.0),
      current_speed_(2.0) {
    
    RCLCPP_INFO(this->get_logger(), "Barka System Simulator Node has been started.");
    
    InitializePublishers();
    
    // Create timer to publish at 1Hz
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&BarkaSystemSimulator::ControlLoop, this));
}

void BarkaSystemSimulator::InitializePublishers() {
    state_pub = this->create_publisher<ros_interfaces::msg::State>(ROS2_VESSEL_STATE_TOPIC, 10);
    obstacle_pub = this->create_publisher<sensor_msgs::msg::NavSatFix>(ROS2_OBSTACLES_TOPIC, 10);
    position_pub = this->create_publisher<sensor_msgs::msg::NavSatFix>(ROS2_POSITION_TOPIC, 10);
    velocity_pub = this->create_publisher<geometry_msgs::msg::Vector3Stamped>(ROS2_VELOCITY_TOPIC, 10);
    waypoint_pub = this->create_publisher<sensor_msgs::msg::NavSatFix>(ROS2_WAYPOINT_TOPIC, 10);
    heading_pub = this->create_publisher<geometry_msgs::msg::Vector3Stamped>(ROS2_HEADING_TOPIC, 10);
    
    RCLCPP_INFO(this->get_logger(), "Publishers initialized");
}

void BarkaSystemSimulator::ControlLoop() {
    // Update simulated boat state (simple random walk)
    current_heading_ += GetRandomDouble(-5.0, 5.0);
    if (current_heading_ > 180.0) current_heading_ -= 360.0;
    if (current_heading_ < -180.0) current_heading_ += 360.0;
    
    current_speed_ = std::max(0.0, std::min(10.0, current_speed_ + GetRandomDouble(-0.5, 0.5)));
    
    // Update position based on heading and speed (simplified)
    double dt = 1.0; // 1 second
    double distance_m = current_speed_ * dt;
    double heading_rad = current_heading_ * M_PI / 180.0;
    
    // Approximate conversion (1 degree lat ~= 111km, lon depends on latitude)
    current_lat_ += (distance_m * cos(heading_rad)) / 111000.0;
    current_lon_ += (distance_m * sin(heading_rad)) / (111000.0 * cos(current_lat_ * M_PI / 180.0));
    
    // Publish all topics
    state_pub->publish(GenerateStateMessage());
    obstacle_pub->publish(GenerateObstacleMessage());
    position_pub->publish(GeneratePositionMessage());
    velocity_pub->publish(GenerateVelocityMessage());
    waypoint_pub->publish(GenerateWaypointMessage());
    heading_pub->publish(GenerateHeadingMessage());
    
    RCLCPP_DEBUG(this->get_logger(), "Published simulated data");
}

double BarkaSystemSimulator::GetRandomDouble(double min, double max) {
    std::uniform_real_distribution<> dis(min, max);
    return dis(gen_);
}

int BarkaSystemSimulator::GetRandomInt(int min, int max) {
    std::uniform_int_distribution<> dis(min, max);
    return dis(gen_);
}

ros_interfaces::msg::State BarkaSystemSimulator::GenerateStateMessage() {
    ros_interfaces::msg::State msg;
    
    // Random mission and state
    std::vector<std::string> missions = {"IDLE", "NAVIGATION", "OBSTACLE_AVOIDANCE", "DOCKING"};
    std::vector<std::string> states = {"MANUAL", "AUTONOMOUS", "EMERGENCY"};
    std::vector<std::string> transitions = {"NONE", "START", "STOP", "CONTINUE"};
    
    msg.mission = missions[GetRandomInt(0, missions.size() - 1)];
    msg.state = states[GetRandomInt(0, states.size() - 1)];
    msg.transition = transitions[GetRandomInt(0, transitions.size() - 1)];
    
    return msg;
}

sensor_msgs::msg::NavSatFix BarkaSystemSimulator::GenerateObstacleMessage() {
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = this->now();
    
    // Generate random obstacle position near the boat
    double obstacle_distance = GetRandomDouble(20.0, 100.0); //
    double obstacle_bearing = GetRandomDouble(0.0, 360.0);
    double bearing_rad = obstacle_bearing * M_PI / 180.0;

    msg.latitude = current_lat_ + (obstacle_distance * cos(bearing_rad)) / 111000.0;
    msg.longitude = current_lon_ + (obstacle_distance * sin(bearing_rad)) / (111000.0 * cos(current_lat_ * M_PI / 180.0));
    msg.altitude = 0.0;

    msg.status.status = 0;
    msg.status.service = 1;
    msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;

    return msg;
}

sensor_msgs::msg::NavSatFix BarkaSystemSimulator::GeneratePositionMessage() {
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "gps";
    
    msg.latitude = current_lat_;
    msg.longitude = current_lon_;
    msg.altitude = GetRandomDouble(0.0, 5.0); // Small waves
    
    msg.status.status = 0; // GPS fix
    msg.status.service = 1; // GPS service
    
    // Position covariance (diagonal, in m^2)
    msg.position_covariance[0] = 1.0; // East
    msg.position_covariance[4] = 1.0; // North
    msg.position_covariance[8] = 4.0; // Up
    msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    
    return msg;
}

geometry_msgs::msg::Vector3Stamped BarkaSystemSimulator::GenerateVelocityMessage() {
    geometry_msgs::msg::Vector3Stamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    
    // Velocity in m/s
    double heading_rad = current_heading_ * M_PI / 180.0;
    msg.vector.x = current_speed_ * cos(heading_rad);  // East-West velocity
    msg.vector.y = current_speed_ * sin(heading_rad);  // North-South velocity
    msg.vector.z = GetRandomDouble(-0.2, 0.2);         // Vertical velocity (waves)
    
    return msg;
}

sensor_msgs::msg::NavSatFix BarkaSystemSimulator::GenerateWaypointMessage() {
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "map";
    
    // Generate a waypoint ahead of current position
    double waypoint_distance = GetRandomDouble(50.0, 200.0); // meters
    double waypoint_bearing = current_heading_ + GetRandomDouble(-30.0, 30.0);
    double bearing_rad = waypoint_bearing * M_PI / 180.0;
    
    msg.latitude = current_lat_ + (waypoint_distance * cos(bearing_rad)) / 111000.0;
    msg.longitude = current_lon_ + (waypoint_distance * sin(bearing_rad)) / (111000.0 * cos(current_lat_ * M_PI / 180.0));
    msg.altitude = 0.0;
    
    msg.status.status = 0;
    msg.status.service = 1;
    msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    
    return msg;
}

geometry_msgs::msg::Vector3Stamped BarkaSystemSimulator::GenerateHeadingMessage() {
    geometry_msgs::msg::Vector3Stamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    
    // Euler angles in degrees
    msg.vector.x = GetRandomDouble(-5.0, 5.0);   // Roll
    msg.vector.y = GetRandomDouble(-5.0, 5.0);   // Pitch
    msg.vector.z = current_heading_;              // Yaw (heading)
    
    return msg;
}