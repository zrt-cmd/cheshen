#include <memory>

#include <rclcpp/rclcpp.hpp>
#include "car1_rknn_perception/vlm_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<car1_rknn_perception::VlmNode>(rclcpp::NodeOptions{});
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
