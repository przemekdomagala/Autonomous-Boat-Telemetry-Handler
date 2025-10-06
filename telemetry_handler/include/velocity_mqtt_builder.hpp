#ifndef VELOCITY_MQTT_BUILDER_HPP
#define VELOCITY_MQTT_BUILDER_HPP

#include <string>
#include <cmath>
#include <geometry_msgs/msg/vector3_stamped.hpp>

inline std::string buildVelocityMqttMessage(const geometry_msgs::msg::Vector3Stamped& velocityData){
    float velocity = std::sqrt(
        velocityData.vector.x * velocityData.vector.x +
        velocityData.vector.y * velocityData.vector.y +
        velocityData.vector.z * velocityData.vector.z
    );
    std::string message = "{";
    message += "\"timestamp\":" + std::to_string(velocityData.header.stamp.sec) + ",";
    message += "\"velocity\":" + std::to_string(velocity) + ",";
    message += "}";
    return message;
}

#endif // VELOCITY_MQTT_BUILDER_HPP