#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "quorum_monitors/camera_monitor_node.hpp"

int main(int argc, char* argv[])
{
  try {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<quorum_monitors::CameraMonitorNode>();

    rclcpp::spin(node);
    rclcpp::shutdown();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("camera_monitor"), "fatal: %s", e.what());
    return 1;
  }
  return 0;
}
