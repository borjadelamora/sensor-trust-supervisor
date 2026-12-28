#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "quorum_monitors/gnss_monitor_node.hpp"

int main(int argc, char* argv[])
{
  try {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<quorum_monitors::GnssMonitorNode>(
        quorum_monitors::GnssMonitorNode::kReferenceLimits,
        quorum_monitors::GnssMonitorNode::kDebounceLimits);

    rclcpp::spin(node);
    rclcpp::shutdown();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("gnss_monitor"), "fatal: %s", e.what());
    return 1;
  }
  return 0;
}
