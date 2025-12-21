#ifndef POSITION_MQTT_BUILDER_HPP
#define POSITION_MQTT_BUILDER_HPP

#include <string>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <iomanip>
#include <sstream>

inline std::string getISOTimestamp(int64_t sec, uint32_t nanosec = 0) {
    auto t = static_cast<std::time_t>(sec);
    std::tm tm = *std::gmtime(&t);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

inline std::string buildPositionMqttMessage(const sensor_msgs::msg::NavSatFix& gpsData, float heading, float velocity){
    std::string message = "{";
    message += "\"timestamp\":\"" + getISOTimestamp(gpsData.header.stamp.sec, gpsData.header.stamp.nanosec) + "\",";
    message += "\"latitude\":" + std::to_string(gpsData.latitude) + ",";
    message += "\"longitude\":" + std::to_string(gpsData.longitude) + ",";
    message += "\"velocity\":" + std::to_string(velocity) + ",";
    message += "\"heading\":" + std::to_string(heading);
    message += "}";
    return message;
}

#endif // POSITION_MQTT_BUILDER_HPP