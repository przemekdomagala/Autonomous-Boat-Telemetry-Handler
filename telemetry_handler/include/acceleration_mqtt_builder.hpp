#ifndef ACCELERATION_MQTT_BUILDER_HPP
#define ACCELERATION_MQTT_BUILDER_HPP

#include <string>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <iomanip>
#include <sstream>
#include <cmath>
#include <chrono>



inline std::string getCurrentISOTimestampAccel() {
    auto now = std::chrono::system_clock::now();
    auto t = std::chrono::system_clock::to_time_t(now);
    std::tm tm = *std::gmtime(&t);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

inline std::string buildAccelerationMqttMessage(const geometry_msgs::msg::Vector3Stamped& accelData){
    float acceleration = std::sqrt(
        accelData.vector.x * accelData.vector.x +
        accelData.vector.y * accelData.vector.y
    );
    std::string message = "{";
    message += "\"timestamp\":\"" + getCurrentISOTimestampAccel() + "\",";
    message += "\"acceleration\":" + std::to_string(acceleration);
    message += "}";
    return message;
}

inline std::string buildAccelerationMqttMessageFromImu(double acceleration){
    std::string message = "{";
    message += "\"timestamp\":\"" + getCurrentISOTimestampAccel() + "\",";
    message += "\"acceleration\":" + std::to_string(acceleration);
    message += "}";
    return message;
}

#endif // ACCELERATION_MQTT_BUILDER_HPP
