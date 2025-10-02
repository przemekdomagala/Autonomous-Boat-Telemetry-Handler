#ifndef TELEMETRY_HANDLER_HPP
#define TELEMETRY_HANDLER_HPP

#include <rclcpp/rclcpp.hpp>

static constexpr auto CAN_BUS_TOPIC = "/from_can_bus";
static constexpr auto VESSEL_STATE_TOPIC = "barka-telemetry/state";
static constexpr auto OBSTACLES_TOPIC = "barka-telemetry/obstacle";
static constexpr auto POSITION_TOPIC = "barka-telemetry/position";
static constexpr auto VELOCITY_TOPIC = "barka-telemetry/velocity";
static constexpr auto WAYPOINT_TOPIC = "barka-telemetry/waypoint";
static constexpr auto CAMERA_TOPIC = "barka-telemetry/camera";

class TelemetryHandler: public rclcpp::Node {

public:
    TelemetryHandler();
    
};

#endif // TELEMETRY_HANDLER_HPP