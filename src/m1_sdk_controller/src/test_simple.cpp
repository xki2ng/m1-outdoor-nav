// 无SDK连接的简化控制器 — 验证节点是否能被发现
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "m1_sdk_controller/msg/robot_state.hpp"

class SimpleNode : public rclcpp::Node {
public:
  SimpleNode() : Node("m1_full_controller") {
    RCLCPP_INFO(get_logger(), "Simple node starting...");
    
    state_pub_ = create_publisher<m1_sdk_controller::msg::RobotState>("/robot_state", 10);
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, [](geometry_msgs::msg::Twist::SharedPtr){});

    create_service<std_srvs::srv::Trigger>("/stand_up",
        [](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr r){ r->success = true; });

    state_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
      m1_sdk_controller::msg::RobotState s;
      state_pub_->publish(s);
    });

    RCLCPP_INFO(get_logger(), "Simple node ready");
  }

private:
  rclcpp::Publisher<m1_sdk_controller::msg::RobotState>::SharedPtr state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(std::make_shared<SimpleNode>());
  exec.spin();
  rclcpp::shutdown();
}
