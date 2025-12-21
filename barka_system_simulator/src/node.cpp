#include <rclcpp/rclcpp.hpp>
#include "barka_system_simulator.hpp"

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BarkaSystemSimulator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
