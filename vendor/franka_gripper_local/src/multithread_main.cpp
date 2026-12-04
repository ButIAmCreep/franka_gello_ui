#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "franka_gripper/gripper_action_server.hpp"
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<franka_gripper::GripperActionServer>(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
