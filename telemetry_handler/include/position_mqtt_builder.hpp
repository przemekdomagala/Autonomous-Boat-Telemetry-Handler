#ifndef POSITION_MQTT_BUILDER_HPP
#define POSITION_MQTT_BUILDER_HPP

#include <string>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

inline std::string buildPositionMqttMessage(const sensor_msgs::msg::NavSatFix& gpsData, float heading){
    std::string message = "{";
    message += "\"timestamp\":" + std::to_string(gpsData.header.stamp.sec) + ",";
    message += "\"latitude\":" + std::to_string(gpsData.latitude) + ",";
    message += "\"longitude\":" + std::to_string(gpsData.longitude) + ",";
    message += "\"heading\":" + std::to_string(heading) + ",";
    message += "}";
    return message;
}

#endif // POSITION_MQTT_BUILDER_HPP