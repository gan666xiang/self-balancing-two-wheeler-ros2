#include "balance_assist_controller/balance_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <cstring>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<balance_assist_controller::BalanceController>();
    
    RCLCPP_INFO(node->get_logger(), "Balance Controller Node Started");
    
    try {
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(), "Exception in balance controller: %s", e.what());
    }
    
    rclcpp::shutdown();
    return 0;
} 