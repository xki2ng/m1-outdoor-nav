// 最小 ROS2 节点测试 — 验证节点是否能被发现
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("test_discovery");
  RCLCPP_INFO(node->get_logger(), "Test node ready");
  
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
}
