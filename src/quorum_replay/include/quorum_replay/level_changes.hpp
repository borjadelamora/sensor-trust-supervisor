#ifndef QUORUM_REPLAY__LEVEL_CHANGES_HPP_
#define QUORUM_REPLAY__LEVEL_CHANGES_HPP_

#include <algorithm>
#include <cstdint>
#include <vector>

#include "quorum_msgs/msg/trust_state.hpp"
#include "rclcpp/time.hpp"

#include "quorum_arbiter/arbiter_node.hpp"
#include "quorum_arbiter/per_sensor.hpp"

namespace quorum_replay {

struct LevelChange {
  quorum_arbiter::SensorId sensor{};
  uint8_t level{};
  int64_t stamp_ns{};

  [[nodiscard]] bool operator==(const LevelChange&) const = default;
};

[[nodiscard]] inline std::vector<LevelChange> level_changes(
    const std::vector<quorum_msgs::msg::TrustState>& states)
{
  std::vector<LevelChange> level_change{};

  // Starting from the first state would hide a ban that is already there
  constexpr uint8_t kTrusted = quorum_msgs::msg::TrustState::LEVEL_TRUSTED;
  quorum_arbiter::PerSensor<uint8_t> current_level{kTrusted, kTrusted, kTrusted};

  for (const quorum_msgs::msg::TrustState& state : states) {
    for (const quorum_arbiter::SensorId sensor_id : quorum_arbiter::kSensors) {
      const uint8_t level = state.level[quorum_arbiter::sensor_constant(sensor_id)];
      if (level != current_level[sensor_id]) {
        current_level[sensor_id] = level;
        level_change.push_back(LevelChange{.sensor = sensor_id,
                                           .level = level,
                                           .stamp_ns = rclcpp::Time{state.stamp}.nanoseconds()});
      }
    }
  }

  return level_change;
}

// sensor_combined comes at 100 Hz of simulated time
constexpr double kImuPeriodS = 0.01;

/// Counted in IMU messages, because px4 stamps jump
[[nodiscard]] inline double flight_time_s(const std::vector<int64_t>& imu_stamps_ns,
                                          int64_t stamp_ns)
{
  const auto it = std::ranges::find_if(
      imu_stamps_ns, [stamp_ns](int64_t imu_stamp_ns) { return imu_stamp_ns >= stamp_ns; });

  return static_cast<double>(it - imu_stamps_ns.begin()) * kImuPeriodS;
}

}  // namespace quorum_replay

#endif  // QUORUM_REPLAY__LEVEL_CHANGES_HPP_
