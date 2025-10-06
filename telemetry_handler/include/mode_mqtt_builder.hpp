#ifndef MODE_MQTT_BUILDER_HPP
#define MODE_MQTT_BUILDER_HPP

#include "barka.h"
#include <string>


inline std::string buildModeJson(barka_vessel_op_mode_t mode){
    std::string json = "{";
    json += "\"timestamp\": " + std::to_string(time(nullptr)) + ",";
    json += "\"mode\": \"" + std::to_string(mode.vessel_operation_mode) + "\"";
    return json + "}";
}

#endif // MODE_MQTT_BUILDER_HPP