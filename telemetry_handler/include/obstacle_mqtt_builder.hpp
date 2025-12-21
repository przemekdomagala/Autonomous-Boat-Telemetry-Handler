#ifndef OBSTACLE_MQTT_BUILDER_HPP
#define OBSTACLE_MQTT_BUILDER_HPP

#include <string>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <iomanip>
#include <sstream>
#include <cmath>
#include <chrono>

inline std::string getISOTimestampObstacle(int64_t sec, uint32_t nanosec = 0) {
    auto t = static_cast<std::time_t>(sec);
    std::tm tm = *std::gmtime(&t);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

inline std::string getCurrentISOTimestampObstacle() {
    auto now = std::chrono::system_clock::now();
    auto t = std::chrono::system_clock::to_time_t(now);
    std::tm tm = *std::gmtime(&t);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

// Haversine formula to calculate distance between two GPS coordinates
inline float calculateDistance(double lat1, double lon1, double lat2, double lon2) {
    const double R = 6371000.0; // Earth's radius in meters
    double lat1_rad = lat1 * M_PI / 180.0;
    double lat2_rad = lat2 * M_PI / 180.0;
    double delta_lat = (lat2 - lat1) * M_PI / 180.0;
    double delta_lon = (lon2 - lon1) * M_PI / 180.0;

    double a = std::sin(delta_lat / 2.0) * std::sin(delta_lat / 2.0) +
               std::cos(lat1_rad) * std::cos(lat2_rad) *
               std::sin(delta_lon / 2.0) * std::sin(delta_lon / 2.0);
    double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));

    return R * c;
}

inline std::string buildObstacleMqttMessage(const sensor_msgs::msg::NavSatFix& obstacleData, 
                                            double boatLat, double boatLon){
    float distance = calculateDistance(boatLat, boatLon, obstacleData.latitude, obstacleData.longitude);
    
    std::string message = "{";
    message += "\"timestamp\":\"" + getISOTimestampObstacle(obstacleData.header.stamp.sec, obstacleData.header.stamp.nanosec) + "\",";
    message += "\"latitude\":" + std::to_string(obstacleData.latitude) + ",";
    message += "\"longitude\":" + std::to_string(obstacleData.longitude) + ",";
    message += "\"distance\":" + std::to_string(distance);
    message += "}";
    return message;
}

#endif // OBSTACLE_MQTT_BUILDER_HPP