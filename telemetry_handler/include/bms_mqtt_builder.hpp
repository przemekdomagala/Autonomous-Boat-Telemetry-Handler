#ifndef BATTERY_MQTT_BUILDER_HPP
#define BATTERY_MQTT_BUILDER_HPP

#include "barka.h"
#include <string>
#include <iomanip>
#include <sstream>
#include <ctime>

inline std::string getCurrentISOTimestamp() {
    auto now = std::time(nullptr);
    std::tm tm = *std::gmtime(&now);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

inline float calculateBatteryVoltage(barka_bms_central_cell_voltages_t voltages) {
    return (voltages.c1 + voltages.c2 + voltages.c3 + voltages.c4) * 0.001 + 4;
}

inline float calculateBatteryVoltage(barka_bms_slave_left_cell_voltages_t voltages) {
    return (voltages.c1 + voltages.c2 + voltages.c3 + voltages.c4) * 0.001 + 4;
}

inline float calculateBatteryVoltage(barka_bms_slave_right_cell_voltages_t voltages) {
    return (voltages.c1 + voltages.c2 + voltages.c3 + voltages.c4) * 0.001 + 4;
}

struct BatteryData {
    float left_voltage = 0.0f;
    float right_voltage = 0.0f;
    float central_voltage = 0.0f;
};

inline std::string buildBatteryJson(const BatteryData& battery){
    std::string json = "{";
    json += "\"timestamp\":\"" + getCurrentISOTimestamp() + "\",";
    json += "\"left_battery_voltage\":" + std::to_string(battery.left_voltage) + ",";
    json += "\"right_battery_voltage\":" + std::to_string(battery.right_voltage) + ",";
    json += "\"central_battery_voltage\":" + std::to_string(battery.central_voltage);
    json += "}";
    return json;
}

inline std::string buildCentralPowerConsumptionJson(barka_bms_central_data_t data){
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"consumption\": " + std::to_string(data.power) + "";
    return json + "}";
}

inline std::string buildLeftPowerConsumptionJson(barka_bms_slave_left_data_t data){
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"consumption\": " + std::to_string(data.power) + "";
    return json + "}";
}

inline std::string buildRightPowerConsumptionJson(barka_bms_slave_right_data_t data){
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"consumption\": " + std::to_string(data.power) + "";
    return json + "}";
}

inline std::string buildTotalPowerConsumptionJson(float consumption){
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"consumption\": " + std::to_string(consumption) + "";
    return json + "}";
}

#endif // BATTERY_MQTT_BUILDER_HPP