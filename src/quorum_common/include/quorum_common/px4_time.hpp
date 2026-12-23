#ifndef QUORUM_COMMON__PX4_TIME_HPP_
#define QUORUM_COMMON__PX4_TIME_HPP_

#include <cstdint>

#include "rclcpp/rclcpp.hpp"

#include "quorum_common/node_defaults.hpp"

namespace quorum_common {

// px4 leaves a stamp it has not filled in at zero
constexpr uint64_t kUnsetStampUs = 0;

[[nodiscard]] constexpr double seconds_from_micros(uint64_t micros)
{
  return static_cast<double>(micros) / 1e6;
}

/// Whether px4 has filled the stamp in, logged by @p node when it has not
[[nodiscard]] inline bool stamped(rclcpp::Node& node, uint64_t stamp_us)
{
  if (stamp_us != kUnsetStampUs) {
    return true;
  }

  RCLCPP_INFO_THROTTLE(node.get_logger(), *node.get_clock(), kLogThrottleMs, "px4 stamp not set");
  return false;
}

}  // namespace quorum_common

#endif  // QUORUM_COMMON__PX4_TIME_HPP_
