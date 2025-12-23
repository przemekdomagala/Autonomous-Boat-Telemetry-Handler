#ifndef POSITION_MQTT_BUILDER_HPP
#define POSITION_MQTT_BUILDER_HPP

#include <string>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <iomanip>
#include <sstream>


inline std::string getCurrentISOTimestampPosition() {
    auto now = std::time(nullptr);
    std::tm tm = *std::gmtime(&now);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

inline std::string buildPositionMqttMessage(const sensor_msgs::msg::NavSatFix& gpsData, float heading){
    std::string message = "{";
    message += "\"timestamp\":\"" + getCurrentISOTimestampPosition() + "\",";
    message += "\"latitude\":" + std::to_string(gpsData.latitude) + ",";
    message += "\"longitude\":" + std::to_string(gpsData.longitude) + ",";
    message += "\"heading\":" + std::to_string(heading);
    message += "}";
    return message;
}

#endif // POSITION_MQTT_BUILDER_HPP