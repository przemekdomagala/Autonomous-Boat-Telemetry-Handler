#include "telemetry_handler.hpp"
#include "mode_mqtt_builder.hpp"
#include "bms_mqtt_builder.hpp"
#include "position_mqtt_builder.hpp"
#include "obstacle_mqtt_builder.hpp"
#include "acceleration_mqtt_builder.hpp"
#include "thrusters_mqtt_builder.hpp"
#include <cstdlib>
#include <cstring>
#include <cmath> 

TelemetryHandler::TelemetryHandler()
    : Node("telemetry_handler"),
      central_voltages{},
      central_data{},
      left_voltages{},
      left_data{},
      right_voltages{},
      right_data{},
      heading{0.0f},
      velocity{0.0f},
      current_latitude{0.0},
      current_longitude{0.0},
      mqtt_client([]() {
          const char* host = std::getenv("MQTT_HOST");
          if (host == nullptr) {
              return std::string("ssl://localhost:8883");
          }
          std::string host_str(host);
          if (host_str.find("://") == std::string::npos) {
              return std::string("ssl://") + host_str;
          }
          return host_str;
      }(), MQTT_CLIENT_ID)
{
    // Get TOPIC_HASH from environment variable
    const char* topic_hash_env = std::getenv("TOPIC_HASH");
    if (topic_hash_env != nullptr && strlen(topic_hash_env) > 0) {
        topic_hash_ = std::string(topic_hash_env);
        RCLCPP_INFO(this->get_logger(), "Using TOPIC_HASH: %s", topic_hash_.c_str());
    } else {
        topic_hash_ = "";
        RCLCPP_INFO(this->get_logger(), "No TOPIC_HASH set, using default topics");
    }

    mqtt_topics = {
        GetTopicWithHash(MQTT_BATTERY_TOPIC_BASE),
        GetTopicWithHash(MQTT_POSITION_TOPIC_BASE),
        GetTopicWithHash(MQTT_MODE_TOPIC_BASE),
        GetTopicWithHash(MQTT_OBSTACLE_TOPIC_BASE),
        GetTopicWithHash(MQTT_MISSION_TOPIC_BASE),
        GetTopicWithHash(MQTT_THRUSTERS_INPUT_TOPIC_BASE),
        GetTopicWithHash(MQTT_ACCELERATION_TOPIC_BASE)
    };

    mqtt_conn_opts.set_keep_alive_interval(20);
    mqtt_conn_opts.set_clean_session(true);
    
    const char* mqtt_username = std::getenv("MQTT_USERNAME");
    const char* mqtt_password = std::getenv("MQTT_PASSWORD");
    
    if (mqtt_username != nullptr) {
        mqtt_conn_opts.set_user_name(mqtt_username);
    }
    if (mqtt_password != nullptr) {
        mqtt_conn_opts.set_password(mqtt_password);
    }

    mqtt::ssl_options sslopts;
    sslopts.set_enable_server_cert_auth(true);
    mqtt_conn_opts.set_ssl(sslopts);

    try {
        const char* mqtt_host = std::getenv("MQTT_HOST");
        RCLCPP_INFO(this->get_logger(), "Connecting to %s...", mqtt_host ? mqtt_host : "localhost:8883");
        mqtt_client.connect(mqtt_conn_opts)->wait();
        RCLCPP_INFO(this->get_logger(), "Connected!");
    } catch (const mqtt::exception& exc) {
        RCLCPP_ERROR(this->get_logger(), "Unable to connect: %s", exc.what());
    }

    central_voltages.c1 = 0;
    central_data.soc = 0;
    left_voltages.c1 = 0;
    left_data.soc = 0;
    right_voltages.c1 = 0;
    right_data.soc = 0;
    
    // Initialize ROS subscribers
    InitializeROSSubscribers();
    RCLCPP_INFO(this->get_logger(), "ROS subscribers initialized");
}

std::string TelemetryHandler::GetTopicWithHash(const std::string& base_topic) {
    if (topic_hash_.empty()) {
        return base_topic;
    }
    return topic_hash_ + "/" + base_topic;
}

void TelemetryHandler::InitializeROSSubscribers(){
    can_sub = this->create_subscription<can_msgs::msg::Frame>(
        ROS2_CAN_BUS_TOPIC, 10, std::bind(&TelemetryHandler::CanCallback, this, std::placeholders::_1));

    state_sub = this->create_subscription<ros_interfaces::msg::State>(
        ROS2_VESSEL_STATE_TOPIC, 10, [this](const ros_interfaces::msg::State::SharedPtr msg) {
            RCLCPP_INFO(this->get_logger(), "Current mission: %s", msg->mission.c_str());
            // Build mission JSON using the mission field
            std::string json = "{";
            json += "\"timestamp\":\"" + getCurrentISOTimestampMode() + "\",";
            json += "\"description\":\"" + msg->mission + "\"";
            json += "}";
            PublishMQTTMessage(GetTopicWithHash(MQTT_MISSION_TOPIC_BASE), json);
        });

    obstacle_sub = this->create_subscription<ros_interfaces::msg::Detection>(
        ROS2_OBSTACLES_TOPIC, 10, [this](const ros_interfaces::msg::Detection::SharedPtr msg) {
            // Calculate global position from relative position
            double obstacle_lat = current_latitude + (msg->y * cos(heading * M_PI / 180.0) - msg->x * sin(heading * M_PI / 180.0)) / 111000.0;
            double obstacle_lon = current_longitude + (msg->y * sin(heading * M_PI / 180.0) + msg->x * cos(heading * M_PI / 180.0)) / (111000.0 * cos(current_latitude * M_PI / 180.0));
            
            RCLCPP_INFO(this->get_logger(), "Obstacle - Global Lat: '%f', Lon: '%f', Distance: '%f'm", obstacle_lat, obstacle_lon, msg->distance);
            
            // Build obstacle JSON with global coordinates
            std::string json = "{";
            json += "\"timestamp\":\"" + getCurrentISOTimestampObstacle() + "\",";
            json += "\"latitude\":" + std::to_string(obstacle_lat) + ",";
            json += "\"longitude\":" + std::to_string(obstacle_lon) + ",";
            json += "\"distance\":" + std::to_string(msg->distance);
            json += "}";
            
            PublishMQTTMessage(GetTopicWithHash(MQTT_OBSTACLE_TOPIC_BASE), json);
        });

    position_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        ROS2_POSITION_TOPIC, 10, [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            current_latitude = msg->latitude;
            current_longitude = msg->longitude;
            RCLCPP_INFO(this->get_logger(), "Position - Lat: '%f', Lon: '%f'", msg->latitude, msg->longitude);
            auto json = buildPositionMqttMessage(*msg, heading, velocity);
            PublishMQTTMessage(GetTopicWithHash(MQTT_POSITION_TOPIC_BASE), json);
        });

    velocity_sub = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
        ROS2_VELOCITY_TOPIC, 10, [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
            velocity = std::sqrt(
                msg->vector.x * msg->vector.x +
                msg->vector.y * msg->vector.y +
                msg->vector.z * msg->vector.z
            );
            RCLCPP_INFO(this->get_logger(), "Velocity: '%f' m/s", velocity);
        });

    acceleration_sub = this->create_subscription<sensor_msgs::msg::Imu>(
        ROS2_ACCELERATION_TOPIC, 10, [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
            // Calculate horizontal acceleration magnitude (excluding Z-axis/gravity)
            double accel_magnitude = std::sqrt(
                msg->linear_acceleration.x * msg->linear_acceleration.x +
                msg->linear_acceleration.y * msg->linear_acceleration.y
            );
            RCLCPP_INFO(this->get_logger(), "Acceleration: '%f' m/s²", accel_magnitude);
            auto json = buildAccelerationMqttMessageFromImu(accel_magnitude);
            PublishMQTTMessage(GetTopicWithHash(MQTT_ACCELERATION_TOPIC_BASE), json);
        });

    heading_sub = this->create_subscription<geometry_msgs::msg::QuaternionStamped>(
        ROS2_HEADING_TOPIC, 10, [this](const geometry_msgs::msg::QuaternionStamped::SharedPtr msg) {
            // Convert quaternion to yaw (heading)
            double qw = msg->quaternion.w;
            double qx = msg->quaternion.x;
            double qy = msg->quaternion.y;
            double qz = msg->quaternion.z;
            
            // Calculate yaw from quaternion
            double siny_cosp = 2.0 * (qw * qz + qx * qy);
            double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
            heading = std::atan2(siny_cosp, cosy_cosp) * 180.0 / M_PI;
            
            // Convert to 0-360 range
            while (heading < 0) heading += 360.0;
            while (heading >= 360.0) heading -= 360.0;
            
            RCLCPP_INFO(this->get_logger(), "Heading: '%f'", heading);
        });
}


void TelemetryHandler::PublishMQTTMessage(const std::string& topic, const std::string& payload) {
    if (!mqtt_client.is_connected()) {
        RCLCPP_WARN(this->get_logger(), "MQTT client not connected. Reconnecting...");
        try {
            mqtt_client.connect(mqtt_conn_opts)->wait();
        } catch (const mqtt::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Reconnection failed: %s", e.what());
            return;
        }
    }

    mqtt::message_ptr msg = mqtt::make_message(topic, payload);
    msg->set_qos(1);
    try {
        mqtt_client.publish(msg);
        RCLCPP_INFO(this->get_logger(), "Published to %s: %s", topic.c_str(), payload.c_str());
    } catch (const mqtt::exception &e) {
        RCLCPP_ERROR(this->get_logger(), "Publish failed: %s", e.what());
    }
}

void TelemetryHandler::PublishBatteryData() {
    BatteryData battery;
    battery.left_voltage = calculateBatteryVoltage(left_voltages);
    battery.right_voltage = calculateBatteryVoltage(right_voltages);
    battery.central_voltage = calculateBatteryVoltage(central_voltages);
    
    std::string json = buildBatteryJson(battery);
    PublishMQTTMessage(GetTopicWithHash(MQTT_BATTERY_TOPIC_BASE), json);
    RCLCPP_INFO(this->get_logger(), "Battery data: %s", json.c_str());
}

void TelemetryHandler::CanCallback(const can_msgs::msg::Frame::SharedPtr msg) {
    switch(msg->id){
        case BARKA_VESSEL_OP_MODE_FRAME_ID: {
            barka_vessel_op_mode_t mode;
            barka_vessel_op_mode_unpack(&mode, msg->data.data(), BARKA_VESSEL_OP_MODE_LENGTH);
            std::string json = buildModeJson(mode);
            PublishMQTTMessage(GetTopicWithHash(MQTT_MODE_TOPIC_BASE), json);
            RCLCPP_INFO(this->get_logger(), "Boat mode: %s", json.c_str());
            break;
        }
        case BARKA_BMS_CENTRAL_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_central_cell_voltages_unpack(&central_voltages, msg->data.data(), BARKA_BMS_CENTRAL_CELL_VOLTAGES_LENGTH);
            if(central_data.soc != 0 && left_data.soc != 0 && right_data.soc != 0){
                PublishBatteryData();
            }
            break;
        }
        case BARKA_BMS_CENTRAL_DATA_FRAME_ID: {
            barka_bms_central_data_unpack(&central_data, msg->data.data(), BARKA_BMS_CENTRAL_DATA_LENGTH);
            if(central_voltages.c1 != 0 && left_voltages.c1 != 0 && right_voltages.c1 != 0){
                PublishBatteryData();
            }
            break;
        }
        case BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_slave_left_cell_voltages_unpack(&left_voltages, msg->data.data(), BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_LENGTH);
            if(left_data.soc != 0 && central_data.soc != 0 && right_data.soc != 0){
                PublishBatteryData();
            }   
            break;
        }
        case BARKA_BMS_SLAVE_LEFT_DATA_FRAME_ID: {
            barka_bms_slave_left_data_unpack(&left_data, msg->data.data(), BARKA_BMS_SLAVE_LEFT_DATA_LENGTH);
            if(left_voltages.c1 != 0 && central_voltages.c1 != 0 && right_voltages.c1 != 0){
                PublishBatteryData();
            }
            break;
        }
        case BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_slave_right_cell_voltages_unpack(&right_voltages, msg->data.data(), BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_LENGTH);
            if(right_data.soc != 0 && central_data.soc != 0 && left_data.soc != 0){
                PublishBatteryData();
            }
            break;
        }
        case BARKA_BMS_SLAVE_RIGHT_DATA_FRAME_ID: {
            barka_bms_slave_right_data_unpack(&right_data, msg->data.data(), BARKA_BMS_SLAVE_RIGHT_DATA_LENGTH);
            if(right_voltages.c1 != 0 && central_voltages.c1 != 0 && left_voltages.c1 != 0){
                PublishBatteryData();
            }
            break;
        }
        case BARKA_MOTOR_SPEED_SP_HL_FRAME_ID: {
            barka_motor_speed_sp_hl_t motor_speed;
            barka_motor_speed_sp_hl_unpack(&motor_speed, msg->data.data(), BARKA_MOTOR_SPEED_SP_HL_LENGTH);
            // Convert from permile (-1000 to 1000) to percentage (-100 to 100)
            float left_thruster = motor_speed.speed_left / 10.0f;
            float right_thruster = motor_speed.speed_right / 10.0f;
            std::string json = buildThrustersInputJson(left_thruster, right_thruster);
            PublishMQTTMessage(GetTopicWithHash(MQTT_THRUSTERS_INPUT_TOPIC_BASE), json);
            RCLCPP_INFO(this->get_logger(), "Thrusters: %s", json.c_str());
            break;
        }
        case BARKA_IMU_ACCEL_FRAME_ID: {
            barka_imu_accel_t imu_accel;
            barka_imu_accel_unpack(&imu_accel, msg->data.data(), BARKA_IMU_ACCEL_LENGTH);
            // Calculate acceleration magnitude from components (convert from 0.01 m/s^2 to m/s^2)
            float accel_x = imu_accel.accel_x * 0.01f;
            float accel_y = imu_accel.accel_y * 0.01f;
            float accel_z = imu_accel.accel_z * 0.01f;
            float acceleration = std::sqrt(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);
            
            std::string json = "{";
            json += "\"timestamp\":\"" + getCurrentISOTimestampMode() + "\",";
            json += "\"acceleration\":" + std::to_string(acceleration);
            json += "}";
            PublishMQTTMessage(GetTopicWithHash(MQTT_ACCELERATION_TOPIC_BASE), json);
            RCLCPP_INFO(this->get_logger(), "Acceleration: %s", json.c_str());
            break;
        }
        default:
            break;
    }
}