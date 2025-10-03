#include "telemetry_handler.hpp"
#include "mode_mqtt_builder.hpp"
#include "bms_mqtt_builder.hpp"

TelemetryHandler::TelemetryHandler(): Node("telemetry_handler"), central_voltages{}, central_data{}, 
left_voltages{}, left_data{}, right_voltages{}, right_data{} {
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

    central_voltages.c1 = -1;
    central_data.soc = -1;
    left_voltages.c1 = -1;
    left_data.soc = -1;
    right_voltages.c1 = -1;
    right_data.soc = -1;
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

void TelemetryHandler::CanCallback(const can_msgs::msg::Frame::SharedPtr msg) {
    switch(msg->id){
        case BARKA_VESSEL_OP_MODE_FRAME_ID: {
            barka_vessel_op_mode_t mode;
            barka_vessel_op_mode_unpack(&mode, msg->data.data(), BARKA_VESSEL_OP_MODE_LENGTH);
            std::string json = BuildModeJson(mode);
            RCLCPP_INFO(this->get_logger(), "Boat mode: %s", json.c_str());
            break;
        }
        case BARKA_BMS_CENTRAL_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_central_cell_voltages_unpack(&central_voltages, msg->data.data(), BARKA_BMS_CENTRAL_CELL_VOLTAGES_LENGTH);
            if(central_data.soc != -1){
                std::string json = BuildCentralBatteryJson(central_voltages, central_data);
                RCLCPP_INFO(this->get_logger(), "Central battery: %s", json.c_str());
            }
            break;
        }
        case BARKA_BMS_CENTRAL_DATA_FRAME_ID: {
            barka_bms_central_data_unpack(&central_data, msg->data.data(), BARKA_BMS_CENTRAL_DATA_LENGTH);
            if(central_voltages.c1 != -1){
                std::string json = BuildCentralBatteryJson(central_voltages, central_data);
                RCLCPP_INFO(this->get_logger(), "Central battery: %s", json.c_str());
            
                std::string power_json = BuildCentralPowerConsumptionJson(central_data);
                RCLCPP_INFO(this->get_logger(), "Central power consumption: %s", power_json.c_str());
            }
            break;
        }
        case BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_slave_left_cell_voltages_unpack(&left_voltages, msg->data.data(), BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_LENGTH);
            if(left_data.soc != -1){
                std::string json = BuildLeftBatteryJson(left_voltages, left_data);
                RCLCPP_INFO(this->get_logger(), "Left battery: %s", json.c_str());
            }   
            break;
        }
        case BARKA_BMS_SLAVE_LEFT_DATA_FRAME_ID: {
            barka_bms_slave_left_data_unpack(&left_data, msg->data.data(), BARKA_BMS_SLAVE_LEFT_DATA_LENGTH);
            if(left_voltages.c1 != -1){
                std::string json = BuildLeftBatteryJson(left_voltages, left_data);
                RCLCPP_INFO(this->get_logger(), "Left battery: %s", json.c_str());

                std::string power_json = BuildLeftPowerConsumptionJson(left_data);
                RCLCPP_INFO(this->get_logger(), "Left power consumption: %s", power_json.c_str());
            }
            break;
        }
        case BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_slave_right_cell_voltages_unpack(&right_voltages, msg->data.data(), BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_LENGTH);
            if(right_data.soc != -1){
                std::string json = BuildRightBatteryJson(right_voltages, right_data);
                RCLCPP_INFO(this->get_logger(), "Right battery: %s", json.c_str());
            }
            break;
        }
        case BARKA_BMS_SLAVE_RIGHT_DATA_FRAME_ID: {
            barka_bms_slave_right_data_unpack(&right_data, msg->data.data(), BARKA_BMS_SLAVE_RIGHT_DATA_LENGTH);
            if(right_voltages.c1 != -1){
                std::string json = BuildRightBatteryJson(right_voltages, right_data);
                RCLCPP_INFO(this->get_logger(), "Right battery: %s", json.c_str());

                std::string power_json = BuildRightPowerConsumptionJson(right_data);
                RCLCPP_INFO(this->get_logger(), "Right power consumption: %s", power_json.c_str());
            }
            break;
        }
        default:
            break;
    }
}