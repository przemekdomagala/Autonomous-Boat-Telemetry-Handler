#ifndef MODE_MQTT_BUILDER_HPP
#define MODE_MQTT_BUILDER_HPP

#include "barka.h"
#include <string>
#include <iomanip>
#include <sstream>

inline std::string getCurrentISOTimestampMode() {
    auto now = std::time(nullptr);
    std::tm tm = *std::gmtime(&now);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << "Z";
    return oss.str();
}

inline std::string getModeString(uint8_t mode) {
    switch(mode) {
        case BARKA_VESSEL_OP_MODE_VESSEL_OPERATION_MODE_OFF_CHOICE:
            return "OFF";
        case BARKA_VESSEL_OP_MODE_VESSEL_OPERATION_MODE_MANUAL_CHOICE:
            return "MANUAL";
        case BARKA_VESSEL_OP_MODE_VESSEL_OPERATION_MODE_AUTO_CHOICE:
            return "AUTO";
        default:
            return "OFF";
    }
}

inline std::string buildModeJson(barka_vessel_op_mode_t mode){
    std::string json = "{";
    json += "\"timestamp\":\"" + getCurrentISOTimestampMode() + "\",";
    json += "\"mode\":\"" + getModeString(mode.vessel_operation_mode) + "\"";
    json += "}";
    return json;
}

#endif // MODE_MQTT_BUILDER_HPP