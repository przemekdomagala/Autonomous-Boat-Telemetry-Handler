#ifndef WAYPOINT_MQTT_BUILDER_HPP
#define WAYPOINT_MQTT_BUILDER_HPP

#include <string>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

inline std::string buildWaypointMqttMessage(const sensor_msgs::msg::NavSatFix& gpsData){
    std::string message = "{";
    message += "\"timestamp\":" + std::to_string(gpsData.header.stamp.sec) + ",";
    message += "\"latitude\":" + std::to_string(gpsData.latitude) + ",";
    message += "\"longitude\":" + std::to_string(gpsData.longitude) + ",";
    message += "}";
    return message;
}

#endif // WAYPOINT_MQTT_BUILDER_HPP