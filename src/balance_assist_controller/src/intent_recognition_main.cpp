#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "balance_assist_controller/intent_recognition_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node =
      std::make_shared<balance_assist_controller::IntentRecognitionNode>();
  RCLCPP_INFO(node->get_logger(), "Intent Recognition Node Started");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
