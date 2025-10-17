#include <barka_system_simulator.hpp>


BarkaSystemSimulator::BarkaSystemSimulator() : Node("barka_system_simulator") {
    RCLCPP_INFO(this->get_logger(), "Barka System Simulator Node has been started.");
}