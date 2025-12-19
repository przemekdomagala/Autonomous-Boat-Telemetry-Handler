#ifndef THRUSTERS_MQTT_BUILDER_HPP
#define THRUSTERS_MQTT_BUILDER_HPP

#include "barka.h"
#include <string>
#include <iomanip>
#include <sstream>

inline std::string getCurrentISOTimestampThrusters() {
    auto now = std::time(nullptr);
    std::tm tm = *std::gmtime(&now);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

inline std::string buildThrustersInputJson(float left_thruster, float right_thruster){
    std::string json = "{";
    json += "\"timestamp\":\"" + getCurrentISOTimestampThrusters() + "\",";
    json += "\"left_thruster\":" + std::to_string(left_thruster) + ",";
    json += "\"right_thruster\":" + std::to_string(right_thruster);
    json += "}";
    return json;
}

#endif // THRUSTERS_MQTT_BUILDER_HPP
