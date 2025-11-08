#include "telemetry_handler.hpp"
#include "mode_mqtt_builder.hpp"
#include "bms_mqtt_builder.hpp"
#include "position_mqtt_builder.hpp"
#include "velocity_mqtt_builder.hpp"
#include "boat_state_mqtt_builder.hpp"
#include "obstacle_mqtt_builder.hpp"
#include "waypoint_mqtt_builder.hpp"
#include <cstdlib>
#include <cstring> 

TelemetryHandler::TelemetryHandler()
    : Node("telemetry_handler"),
      central_voltages{},
      central_data{},
      left_voltages{},
      left_data{},
      right_voltages{},
      right_data{},
      heading{0.0f},
      power_consumption_left{0.0f},
      power_consumption_right{0.0f},
      power_consumption_central{0.0f},
      mqtt_client(std::getenv("MQTT_HOST"))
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
        GetTopicWithHash(MQTT_BATTERY_LEFT_TOPIC_BASE),
        GetTopicWithHash(MQTT_BATTERY_RIGHT_TOPIC_BASE),
        GetTopicWithHash(MQTT_BATTERY_CENTRAL_TOPIC_BASE),
        GetTopicWithHash(MQTT_POSITION_TOPIC_BASE),
        GetTopicWithHash(MQTT_VELOCITY_TOPIC_BASE),
        GetTopicWithHash(MQTT_POWER_CONSUMPTION_TOPIC_BASE),
        GetTopicWithHash(MQTT_BOAT_MODE_TOPIC_BASE),
        GetTopicWithHash(MQTT_OBSTACLE_POS_TOPIC_BASE),
        GetTopicWithHash(MQTT_WAYPOINT_TOPIC_BASE),
        GetTopicWithHash(MQTT_BOAT_STATE_TOPIC_BASE)
    };

    mqtt_conn_opts.set_keep_alive_interval(20);
    mqtt_conn_opts.set_clean_session(true);
    mqtt_conn_opts.set_user_name(std::getenv("MQTT_USERNAME"));
    mqtt_conn_opts.set_password(std::getenv("MQTT_PASSWORD"));

    mqtt::ssl_options sslopts;
    sslopts.set_enable_server_cert_auth(true);
    mqtt_conn_opts.set_ssl(sslopts);

    try {
        RCLCPP_INFO(this->get_logger(), "Connecting to %s...", std::getenv("MQTT_HOST"));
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
        ROS2_CAN_BUS_TOPIC, 10, [](const can_msgs::msg::Frame::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "I heard: '%d'", msg->id);
        });

    state_sub = this->create_subscription<ros_interfaces::msg::State>(
        ROS2_VESSEL_STATE_TOPIC, 10, [this](const ros_interfaces::msg::State::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Current mission: %s", msg->mission.c_str());
            auto json = buildBoatStateJson(*msg);
            PublishMQTTMessage(GetTopicWithHash(MQTT_BOAT_STATE_TOPIC_BASE), json);
        });

    obstacle_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        ROS2_OBSTACLES_TOPIC, 10, [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Lat: '%f', Lon: '%f'", msg->latitude, msg->longitude);
            auto json = buildObstacleMqttMessage(*msg);
            PublishMQTTMessage(GetTopicWithHash(MQTT_OBSTACLE_POS_TOPIC_BASE), json);
        });

    position_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        ROS2_POSITION_TOPIC, 10, [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Lat: '%f', Lon: '%f'", msg->latitude, msg->longitude);
            auto json = buildPositionMqttMessage(*msg, heading);
            PublishMQTTMessage(GetTopicWithHash(MQTT_POSITION_TOPIC_BASE), json);
        });

    velocity_sub = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
        ROS2_VELOCITY_TOPIC, 10, [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "velocity x: '%f', y: '%f', z: '%f'", msg->vector.x, msg->vector.y, msg->vector.z);
            auto json = buildVelocityMqttMessage(*msg);
            PublishMQTTMessage(GetTopicWithHash(MQTT_VELOCITY_TOPIC_BASE), json);
        });

    waypoints_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        ROS2_WAYPOINT_TOPIC, 10, [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Lat: '%f', Lon: '%f'", msg->latitude, msg->longitude);
            auto json = buildWaypointMqttMessage(*msg);
            PublishMQTTMessage(GetTopicWithHash(MQTT_WAYPOINT_TOPIC_BASE), json);
        });

    camera_sub = this->create_subscription<sensor_msgs::msg::Image>(
        ROS2_CAMERA_TOPIC, 10, [](const sensor_msgs::msg::Image::SharedPtr msg) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "New image received with height: '%d' and width: '%d'", msg->height, msg->width);
        });

    heading_sub = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
        ROS2_HEADING_TOPIC, 10, [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
            heading = (-1.0 * msg->vector.z) < 0 ? 360 + (-1.0 * msg->vector.z) : (-1.0 * msg->vector.z);
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Heading: '%f'", heading);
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

void TelemetryHandler::ControlLoop() {
    float power_consumption = power_consumption_left + power_consumption_right + power_consumption_central;
    std::string json = buildTotalPowerConsumptionJson(power_consumption);
    PublishMQTTMessage(GetTopicWithHash(MQTT_POWER_CONSUMPTION_TOPIC_BASE), json);
    power_consumption_left = 0.0f;
    power_consumption_right = 0.0f;
    power_consumption_central = 0.0f;
}

void TelemetryHandler::CanCallback(const can_msgs::msg::Frame::SharedPtr msg) {
    switch(msg->id){
        case BARKA_VESSEL_OP_MODE_FRAME_ID: {
            barka_vessel_op_mode_t mode;
            barka_vessel_op_mode_unpack(&mode, msg->data.data(), BARKA_VESSEL_OP_MODE_LENGTH);
            std::string json = buildModeJson(mode);
            PublishMQTTMessage(GetTopicWithHash(MQTT_BOAT_MODE_TOPIC_BASE), json);
            RCLCPP_INFO(this->get_logger(), "Boat mode: %s", json.c_str());
            break;
        }
        case BARKA_BMS_CENTRAL_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_central_cell_voltages_unpack(&central_voltages, msg->data.data(), BARKA_BMS_CENTRAL_CELL_VOLTAGES_LENGTH);
            if(central_data.soc != 0){
                std::string json = buildCentralBatteryJson(central_voltages, central_data);
                PublishMQTTMessage(GetTopicWithHash(MQTT_BATTERY_CENTRAL_TOPIC_BASE), json);
                RCLCPP_INFO(this->get_logger(), "Central battery: %s", json.c_str());
            }
            break;
        }
        case BARKA_BMS_CENTRAL_DATA_FRAME_ID: {
            barka_bms_central_data_unpack(&central_data, msg->data.data(), BARKA_BMS_CENTRAL_DATA_LENGTH);
            if(central_voltages.c1 != 0){
                std::string json = buildCentralBatteryJson(central_voltages, central_data);
                RCLCPP_INFO(this->get_logger(), "Central battery: %s", json.c_str());
                PublishMQTTMessage(GetTopicWithHash(MQTT_BATTERY_CENTRAL_TOPIC_BASE), json);
                power_consumption_central = central_data.power;
            }
            break;
        }
        case BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_slave_left_cell_voltages_unpack(&left_voltages, msg->data.data(), BARKA_BMS_SLAVE_LEFT_CELL_VOLTAGES_LENGTH);
            if(left_data.soc != 0){
                std::string json = buildLeftBatteryJson(left_voltages, left_data);
                RCLCPP_INFO(this->get_logger(), "Left battery: %s", json.c_str());
                PublishMQTTMessage(GetTopicWithHash(MQTT_BATTERY_LEFT_TOPIC_BASE), json);
            }   
            break;
        }
        case BARKA_BMS_SLAVE_LEFT_DATA_FRAME_ID: {
            barka_bms_slave_left_data_unpack(&left_data, msg->data.data(), BARKA_BMS_SLAVE_LEFT_DATA_LENGTH);
            if(left_voltages.c1 != 0){
                std::string json = buildLeftBatteryJson(left_voltages, left_data);
                RCLCPP_INFO(this->get_logger(), "Left battery: %s", json.c_str());
                PublishMQTTMessage(GetTopicWithHash(MQTT_BATTERY_LEFT_TOPIC_BASE), json);
                power_consumption_left = left_data.power;
            }
            break;
        }
        case BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_FRAME_ID: {
            barka_bms_slave_right_cell_voltages_unpack(&right_voltages, msg->data.data(), BARKA_BMS_SLAVE_RIGHT_CELL_VOLTAGES_LENGTH);
            if(right_data.soc != 0){
                std::string json = buildRightBatteryJson(right_voltages, right_data);
                RCLCPP_INFO(this->get_logger(), "Right battery: %s", json.c_str());
                PublishMQTTMessage(GetTopicWithHash(MQTT_BATTERY_RIGHT_TOPIC_BASE), json);
            }
            break;
        }
        case BARKA_BMS_SLAVE_RIGHT_DATA_FRAME_ID: {
            barka_bms_slave_right_data_unpack(&right_data, msg->data.data(), BARKA_BMS_SLAVE_RIGHT_DATA_LENGTH);
            if(right_voltages.c1 != 0){
                std::string json = buildRightBatteryJson(right_voltages, right_data);
                RCLCPP_INFO(this->get_logger(), "Right battery: %s", json.c_str());
                PublishMQTTMessage(GetTopicWithHash(MQTT_BATTERY_RIGHT_TOPIC_BASE), json);
                power_consumption_right = right_data.power;
            }
            break;
        }
        default:
            break;
    }
}