#ifndef QUORUM_COMMON__PX4_CONVERSIONS_HPP_
#define QUORUM_COMMON__PX4_CONVERSIONS_HPP_

#include <cstdint>

#include "builtin_interfaces/msg/time.hpp"
#include "px4_msgs/msg/sensor_combined.hpp"
#include "px4_msgs/msg/sensor_gps.hpp"
#include "px4_msgs/msg/vehicle_air_data.hpp"
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "px4_msgs/msg/vehicle_optical_flow_vel.hpp"
#include "rclcpp/time.hpp"

#include "quorum_common/px4_time.hpp"
#include "quorum_common/velocity_reference.hpp"

namespace quorum_common {

/// px4 counts microseconds and rclcpp::Time nanoseconds
[[nodiscard]] inline builtin_interfaces::msg::Time stamp_from_micros(uint64_t micros)
{
  return rclcpp::Time{static_cast<int64_t>(micros) * 1000};
}

[[nodiscard]] inline AttitudeSample attitude_from_msg(const px4_msgs::msg::VehicleAttitude& msg)
{
  const Attitude attitude{.w = static_cast<double>(msg.q[0]),
                          .x = static_cast<double>(msg.q[1]),
                          .y = static_cast<double>(msg.q[2]),
                          .z = static_cast<double>(msg.q[3])};

  return AttitudeSample{.attitude = attitude, .time_s = seconds_from_micros(msg.timestamp)};
}

[[nodiscard]] inline ImuSample imu_from_msg(const px4_msgs::msg::SensorCombined& msg)
{
  const double time_s = seconds_from_micros(msg.timestamp);

  const AccelerationFrd acceleration{.forward_mps2 = static_cast<double>(msg.accelerometer_m_s2[0]),
                                     .right_mps2 = static_cast<double>(msg.accelerometer_m_s2[1]),
                                     .down_mps2 = static_cast<double>(msg.accelerometer_m_s2[2])};

  return ImuSample{.acceleration = acceleration, .time_s = time_s};
}

[[nodiscard]] inline VelocityNed gnss_from_msg(const px4_msgs::msg::SensorGps& msg)
{
  return VelocityNed{.north_mps = static_cast<double>(msg.vel_n_m_s),
                     .east_mps = static_cast<double>(msg.vel_e_m_s),
                     .down_mps = static_cast<double>(msg.vel_d_m_s)};
}

[[nodiscard]] inline double gnss_altitude_msl_m(const px4_msgs::msg::SensorGps& msg)
{
  return msg.altitude_msl_m;
}

[[nodiscard]] inline double baro_altitude_msl_m(const px4_msgs::msg::VehicleAirData& msg)
{
  return static_cast<double>(msg.baro_alt_meter);
}

[[nodiscard]] inline VelocityNe flow_from_msg(const px4_msgs::msg::VehicleOpticalFlowVel& msg)
{
  return VelocityNe{.north_mps = static_cast<double>(msg.vel_ne[0]),
                    .east_mps = static_cast<double>(msg.vel_ne[1])};
}

}  // namespace quorum_common

#endif  // QUORUM_COMMON__PX4_CONVERSIONS_HPP_
