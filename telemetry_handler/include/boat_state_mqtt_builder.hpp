#ifndef BOAT_STATE_MQTT_BUILDER_HPP
#define BOAT_STATE_MQTT_BUILDER_HPP

#include <string>
#include <ros_interfaces/msg/state.hpp>

inline std::string buildBoatStateJson(ros_interfaces::msg::State state){
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"mission\": \"" + state.mission + "\",";
    json += "\"state\": \"" + state.state + "\",";
    json += "\"transition\": \"" + state.transition + "\"";
    json += "}";
    return json;
}

#endif // BOAT_STATE_MQTT_BUILDER_HPP