#ifndef BATTERY_MQTT_BUILDER_HPP
#define BATTERY_MQTT_BUILDER_HPP

#include "barka.h"
#include <string>


inline std::string buildCentralBatteryJson(barka_bms_central_cell_voltages_t voltages, barka_bms_central_data_t data){
    
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"percentage\": " + std::to_string(data.soc * 0.001) + ",";
    json += "\"voltage1\": " + std::to_string(voltages.c1 * 0.001 + 1) + ",";
    json += "\"voltage2\": " + std::to_string(voltages.c2 * 0.001 + 1) + ",";
    json += "\"voltage3\": " + std::to_string(voltages.c3 * 0.001 + 1) + ",";
    json += "\"voltage4\": " + std::to_string(voltages.c4 * 0.001 + 1) + ",";

    return json + "}";
}

inline std::string buildLeftBatteryJson(barka_bms_slave_left_cell_voltages_t voltages, barka_bms_slave_left_data_t data){
    
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"percentage\": " + std::to_string(data.soc * 0.001) + ",";
    json += "\"voltage1\": " + std::to_string(voltages.c1 * 0.001 + 1) + ",";
    json += "\"voltage2\": " + std::to_string(voltages.c2 * 0.001 + 1) + ",";
    json += "\"voltage3\": " + std::to_string(voltages.c3 * 0.001 + 1) + ",";
    json += "\"voltage4\": " + std::to_string(voltages.c4 * 0.001 + 1) + ",";

    return json + "}";
}

inline std::string buildRightBatteryJson(barka_bms_slave_right_cell_voltages_t voltages, barka_bms_slave_right_data_t data){
    
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"percentage\": " + std::to_string(data.soc * 0.001) + ",";
    json += "\"voltage1\": " + std::to_string(voltages.c1 * 0.001 + 1) + ",";
    json += "\"voltage2\": " + std::to_string(voltages.c2 * 0.001 + 1) + ",";
    json += "\"voltage3\": " + std::to_string(voltages.c3 * 0.001 + 1) + ",";
    json += "\"voltage4\": " + std::to_string(voltages.c4 * 0.001 + 1) + ",";

    return json + "}";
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