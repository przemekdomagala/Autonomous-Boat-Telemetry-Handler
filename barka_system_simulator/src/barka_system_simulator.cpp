#include <barka_system_simulator.hpp>
#include <cmath>

BarkaSystemSimulator::BarkaSystemSimulator() 
    : Node("barka_system_simulator"),
      gen_(rd_()),
      current_lat_(50.049683),  
      current_lon_(19.944544),
      current_heading_(0.0),
      current_speed_(2.0),
      current_mode_(BARKA_VESSEL_OP_MODE_VESSEL_OPERATION_MODE_AUTO_CHOICE) {
    
    // Declare and get parameter for real data mode
    this->declare_parameter("real_data_mode", false);
    real_data_mode_ = this->get_parameter("real_data_mode").as_bool();
    
    if (real_data_mode_) {
        RCLCPP_INFO(this->get_logger(), "Barka System Simulator - REAL DATA MODE (only /state and /fused_detection)");
    } else {
        RCLCPP_INFO(this->get_logger(), "Barka System Simulator - FULL SIMULATION MODE");
    }
    
    InitializePublishers();
    
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&BarkaSystemSimulator::ControlLoop, this));
}

void BarkaSystemSimulator::InitializePublishers() {
    // Always create publishers for topics not in rosbag
    state_pub = this->create_publisher<ros_interfaces::msg::State>(ROS2_VESSEL_STATE_TOPIC, 10);
    obstacle_pub = this->create_publisher<ros_interfaces::msg::Detection>(ROS2_OBSTACLES_TOPIC, 10);
    
    // Only create full simulation publishers if not in real data mode
    if (!real_data_mode_) {
        can_pub = this->create_publisher<can_msgs::msg::Frame>(ROS2_CAN_BUS_TOPIC, 10);
        position_pub = this->create_publisher<sensor_msgs::msg::NavSatFix>(ROS2_POSITION_TOPIC, 10);
        velocity_pub = this->create_publisher<geometry_msgs::msg::Vector3Stamped>(ROS2_VELOCITY_TOPIC, 10);
        heading_pub = this->create_publisher<geometry_msgs::msg::QuaternionStamped>(ROS2_HEADING_TOPIC, 10);
        imu_pub = this->create_publisher<sensor_msgs::msg::Imu>(ROS2_IMU_TOPIC, 10);
    }
    
    RCLCPP_INFO(this->get_logger(), "Publishers initialized");
}

void BarkaSystemSimulator::ControlLoop() {
    current_heading_ += GetRandomDouble(-5.0, 5.0);
    std::clamp(current_heading_, 0.0, 360.0);
    
    current_speed_ = std::max(0.0, std::min(10.0, current_speed_ + GetRandomDouble(-0.5, 0.5)));
    
    // Update position based on speed and heading
    double heading_rad = current_heading_ * M_PI / 180.0;
    double distance_m = current_speed_ * 0.1; // 0.1 seconds between updates
    current_lat_ += (distance_m * cos(heading_rad)) / 111000.0;
    current_lon_ += (distance_m * sin(heading_rad)) / (111000.0 * cos(current_lat_ * M_PI / 180.0));
    
    // Always publish topics not in rosbag
    state_pub->publish(GenerateStateMessage());
    obstacle_pub->publish(GenerateObstacleMessage());
    
    // Only publish full simulation data if not in real data mode
    if (!real_data_mode_) {
        // Publish CAN messages
        can_pub->publish(GenerateVesselOpModeMessage());
        can_pub->publish(GenerateBMSCentralCellVoltagesMessage());
        can_pub->publish(GenerateBMSCentralDataMessage());
        can_pub->publish(GenerateBMSSlaveLeftCellVoltagesMessage());
        can_pub->publish(GenerateBMSSlaveLeftDataMessage());
        can_pub->publish(GenerateBMSSlaveRightCellVoltagesMessage());
        can_pub->publish(GenerateBMSSlaveRightDataMessage());
        can_pub->publish(GenerateMotorSpeedMessage());
        can_pub->publish(GenerateIMUAccelMessage());
        
        // Publish regular ROS2 messages
        position_pub->publish(GeneratePositionMessage());
        velocity_pub->publish(GenerateVelocityMessage());
        heading_pub->publish(GenerateHeadingMessage());
        imu_pub->publish(GenerateImuMessage());
    }
    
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
    std::vector<std::string> states = {"MANUAL", "AUTONOMOUS", "OFF"};
    std::vector<std::string> transitions = {"NONE", "START", "STOP", "CONTINUE"};
    
    msg.mission = missions[GetRandomInt(0, missions.size() - 1)];
    msg.state = states[GetRandomInt(0, states.size() - 1)];
    msg.transition = transitions[GetRandomInt(0, transitions.size() - 1)];
    
    return msg;
}

ros_interfaces::msg::Detection BarkaSystemSimulator::GenerateObstacleMessage() {
    ros_interfaces::msg::Detection msg;
    
    // Generate random obstacle position relative to boat (in meters)
    double obstacle_distance = GetRandomDouble(5.0, 50.0); 
    double obstacle_bearing = GetRandomDouble(-M_PI, M_PI);
    
    // Position relative to boat
    msg.x = obstacle_distance * cos(obstacle_bearing);
    msg.y = obstacle_distance * sin(obstacle_bearing);
    msg.distance = obstacle_distance;
    msg.heading_diff = obstacle_bearing;
    
    msg.detection_class = ros_interfaces::msg::Detection::DETECTION_CLASS_OBSTACLE;
    msg.detection_type = ros_interfaces::msg::Detection::DETECTION_TYPE_OBSTACLE;
    
    // Bounding box (simulated)
    msg.bbox_x0 = GetRandomDouble(0.0, 100.0);
    msg.bbox_x1 = msg.bbox_x0 + GetRandomDouble(20.0, 50.0);
    msg.bbox_y0 = GetRandomDouble(0.0, 100.0);
    msg.bbox_y1 = msg.bbox_y0 + GetRandomDouble(20.0, 50.0);
    msg.area = (msg.bbox_x1 - msg.bbox_x0) * (msg.bbox_y1 - msg.bbox_y0);

    return msg;
}

sensor_msgs::msg::NavSatFix BarkaSystemSimulator::GeneratePositionMessage() {
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "gps";
    
    msg.latitude = current_lat_;
    msg.longitude = current_lon_;
    msg.altitude = GetRandomDouble(0.0, 5.0); 
    
    msg.status.status = 0; 
    msg.status.service = 1; 
    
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
    msg.vector.x = current_speed_ * cos(heading_rad);  
    msg.vector.y = current_speed_ * sin(heading_rad);  
    msg.vector.z = GetRandomDouble(-0.2, 0.2);         // Vertical velocity (waves)
    
    return msg;
}

geometry_msgs::msg::QuaternionStamped BarkaSystemSimulator::GenerateHeadingMessage() {
    geometry_msgs::msg::QuaternionStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    
    // Convert heading (yaw) to quaternion
    double roll = GetRandomDouble(-5.0, 5.0) * M_PI / 180.0;
    double pitch = GetRandomDouble(-5.0, 5.0) * M_PI / 180.0;
    double yaw = current_heading_ * M_PI / 180.0;
    
    // Simplified quaternion from euler angles
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);
    double cp = cos(pitch * 0.5);
    double sp = sin(pitch * 0.5);
    double cr = cos(roll * 0.5);
    double sr = sin(roll * 0.5);
    
    msg.quaternion.w = cr * cp * cy + sr * sp * sy;
    msg.quaternion.x = sr * cp * cy - cr * sp * sy;
    msg.quaternion.y = cr * sp * cy + sr * cp * sy;
    msg.quaternion.z = cr * cp * sy - sr * sp * cy;
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateVesselOpModeMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_VESSEL_OP_MODE_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_VESSEL_OP_MODE_LENGTH;
    
    barka_vessel_op_mode_t mode;
    mode.vessel_operation_mode = current_mode_;
    
    barka_vessel_op_mode_pack(msg.data.data(), &mode, BARKA_VESSEL_OP_MODE_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateBMSCentralCellVoltagesMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_BMS_CENTRAL_CELL_VOLTAGES_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_BMS_CENTRAL_CELL_VOLTAGES_LENGTH;
    
    barka_bms_central_cell_voltages_t voltages;
    // Simulate cell voltages (in mV, around 3.7V per cell = 3700mV)
    voltages.c1 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c2 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c3 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c4 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.sum = voltages.c1 + voltages.c2 + voltages.c3 + voltages.c4;
    
    barka_bms_central_cell_voltages_pack(msg.data.data(), &voltages, BARKA_BMS_CENTRAL_CELL_VOLTAGES_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateBMSCentralDataMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_BMS_CENTRAL_DATA_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_BMS_CENTRAL_DATA_LENGTH;
    
    barka_bms_central_data_t data;
    data.temperature = static_cast<int16_t>(GetRandomDouble(200, 350)); // 20-35°C in 0.1°C units
    data.current = static_cast<int16_t>(GetRandomDouble(0, 5000));      // 0-5A in mA
    data.power = static_cast<int16_t>(GetRandomDouble(0, 100));         // 0-100W
    data.soc = static_cast<uint16_t>(GetRandomDouble(700, 1000));       // 70-100% in 0.1% units
    
    barka_bms_central_data_pack(msg.data.data(), &data, BARKA_BMS_CENTRAL_DATA_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateBMSSlaveLeftCellVoltagesMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_LENGTH;
    
    barka_bms_slave_left_cell_voltages_t voltages;
    voltages.c1 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c2 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c3 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c4 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.sum = voltages.c1 + voltages.c2 + voltages.c3 + voltages.c4;
    
    barka_bms_slave_left_cell_voltages_pack(msg.data.data(), &voltages, BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateBMSSlaveLeftDataMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_BMS_SLAVE_LEFT_DATA_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_BMS_SLAVE_LEFT_DATA_LENGTH;
    
    barka_bms_slave_left_data_t data;
    data.temperature = static_cast<int16_t>(GetRandomDouble(200, 350));
    data.current = static_cast<int16_t>(GetRandomDouble(0, 5000));
    data.power = static_cast<int16_t>(GetRandomDouble(0, 100));
    data.soc = static_cast<uint16_t>(GetRandomDouble(700, 1000));
    
    barka_bms_slave_left_data_pack(msg.data.data(), &data, BARKA_BMS_SLAVE_LEFT_DATA_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateBMSSlaveRightCellVoltagesMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_LENGTH;
    
    barka_bms_slave_right_cell_voltages_t voltages;
    voltages.c1 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c2 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c3 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.c4 = static_cast<uint16_t>(GetRandomDouble(3500, 3900));
    voltages.sum = voltages.c1 + voltages.c2 + voltages.c3 + voltages.c4;
    
    barka_bms_slave_right_cell_voltages_pack(msg.data.data(), &voltages, BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateBMSSlaveRightDataMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_BMS_SLAVE_RIGHT_DATA_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_BMS_SLAVE_RIGHT_DATA_LENGTH;
    
    barka_bms_slave_right_data_t data;
    data.temperature = static_cast<int16_t>(GetRandomDouble(200, 350));
    data.current = static_cast<int16_t>(GetRandomDouble(0, 5000));
    data.power = static_cast<int16_t>(GetRandomDouble(0, 100));
    data.soc = static_cast<uint16_t>(GetRandomDouble(700, 1000));
    
    barka_bms_slave_right_data_pack(msg.data.data(), &data, BARKA_BMS_SLAVE_RIGHT_DATA_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateMotorSpeedMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_MOTOR_SPEED_SP_HL_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_MOTOR_SPEED_SP_HL_LENGTH;
    
    barka_motor_speed_sp_hl_t motor_speed;
    // Simulate realistic motor speeds (permile: -1000 to 1000)
    motor_speed.speed_left = static_cast<int16_t>(GetRandomDouble(-500, 800));
    motor_speed.speed_right = static_cast<int16_t>(GetRandomDouble(-500, 800));
    
    barka_motor_speed_sp_hl_pack(msg.data.data(), &motor_speed, BARKA_MOTOR_SPEED_SP_HL_LENGTH);
    
    return msg;
}

can_msgs::msg::Frame BarkaSystemSimulator::GenerateIMUAccelMessage() {
    can_msgs::msg::Frame msg;
    msg.header.stamp = this->now();
    msg.id = BARKA_IMU_ACCEL_FRAME_ID;
    msg.is_extended = false;
    msg.is_rtr = false;
    msg.is_error = false;
    msg.dlc = BARKA_IMU_ACCEL_LENGTH;
    
    barka_imu_accel_t imu_accel;
    // Simulate acceleration with gravity and motion (in 0.01 m/s^2 units)
    imu_accel.accel_x = static_cast<int16_t>(GetRandomDouble(-100, 300));  // -1 to 3 m/s^2
    imu_accel.accel_y = static_cast<int16_t>(GetRandomDouble(-100, 100));  // -1 to 1 m/s^2
    imu_accel.accel_z = static_cast<int16_t>(GetRandomDouble(900, 1100));  // ~10 m/s^2 (gravity + waves)
    
    barka_imu_accel_pack(msg.data.data(), &imu_accel, BARKA_IMU_ACCEL_LENGTH);
    
    return msg;
}

sensor_msgs::msg::Imu BarkaSystemSimulator::GenerateImuMessage() {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "imu_link";
    
    // Orientation (quaternion from current heading)
    double roll = GetRandomDouble(-5.0, 5.0) * M_PI / 180.0;
    double pitch = GetRandomDouble(-5.0, 5.0) * M_PI / 180.0;
    double yaw = current_heading_ * M_PI / 180.0;
    
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);
    double cp = cos(pitch * 0.5);
    double sp = sin(pitch * 0.5);
    double cr = cos(roll * 0.5);
    double sr = sin(roll * 0.5);
    
    msg.orientation.w = cr * cp * cy + sr * sp * sy;
    msg.orientation.x = sr * cp * cy - cr * sp * sy;
    msg.orientation.y = cr * sp * cy + sr * cp * sy;
    msg.orientation.z = cr * cp * sy - sr * sp * cy;
    
    // Angular velocity (rad/s)
    msg.angular_velocity.x = GetRandomDouble(-0.1, 0.1);
    msg.angular_velocity.y = GetRandomDouble(-0.1, 0.1);
    msg.angular_velocity.z = GetRandomDouble(-0.05, 0.05);
    
    // Linear acceleration (m/s^2) including gravity
    msg.linear_acceleration.x = GetRandomDouble(-1.0, 3.0);
    msg.linear_acceleration.y = GetRandomDouble(-1.0, 1.0);
    msg.linear_acceleration.z = 9.81 + GetRandomDouble(-0.5, 0.5);  // Gravity + waves
    
    // Set covariances
    for (int i = 0; i < 9; i++) {
        msg.orientation_covariance[i] = 0.0;
        msg.angular_velocity_covariance[i] = 0.0;
        msg.linear_acceleration_covariance[i] = 0.0;
    }
    msg.orientation_covariance[0] = 0.01;
    msg.orientation_covariance[4] = 0.01;
    msg.orientation_covariance[8] = 0.01;
    msg.angular_velocity_covariance[0] = 0.001;
    msg.angular_velocity_covariance[4] = 0.001;
    msg.angular_velocity_covariance[8] = 0.001;
    msg.linear_acceleration_covariance[0] = 0.1;
    msg.linear_acceleration_covariance[4] = 0.1;
    msg.linear_acceleration_covariance[8] = 0.1;
    
    return msg;
}