#include "telemetry_handler.hpp"

TelemetryHandler::TelemetryHandler(): Node("telemetry_handler") {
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
}

void TelemetryHandler::InitializeROSSubscribers(){
    
}

void TelemetryHandler::ControlLoop(){

}