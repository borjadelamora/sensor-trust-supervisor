#include <gtest/gtest.h>

#include "quorum_common/px4_conversions.hpp"

namespace quorum_common {
namespace {

// Different on every axis, so a swapped pair fails
TEST(Px4Conversions, KeepsTheQuaternionOrder)
{
  px4_msgs::msg::VehicleAttitude msg;
  msg.timestamp = 2'500'000;
  msg.q = {0.5F, -0.25F, 0.125F, 1.0F};

  const AttitudeSample sample = attitude_from_msg(msg);

  EXPECT_DOUBLE_EQ(sample.attitude.w, 0.5);
  EXPECT_DOUBLE_EQ(sample.attitude.x, -0.25);
  EXPECT_DOUBLE_EQ(sample.attitude.y, 0.125);
  EXPECT_DOUBLE_EQ(sample.attitude.z, 1.0);
  EXPECT_DOUBLE_EQ(sample.time_s, 2.5);
}

TEST(Px4Conversions, KeepsTheBodyAxes)
{
  px4_msgs::msg::SensorCombined msg;
  msg.timestamp = 2'500'000;
  msg.accelerometer_m_s2 = {0.5F, -0.25F, -9.5F};

  const ImuSample sample = imu_from_msg(msg);

  EXPECT_DOUBLE_EQ(sample.acceleration.forward_mps2, 0.5);
  EXPECT_DOUBLE_EQ(sample.acceleration.right_mps2, -0.25);
  EXPECT_DOUBLE_EQ(sample.acceleration.down_mps2, -9.5);
  EXPECT_DOUBLE_EQ(sample.time_s, 2.5);
}

TEST(Px4Conversions, KeepsTheVelocityAxes)
{
  px4_msgs::msg::SensorGps fix;
  fix.vel_n_m_s = 0.5F;
  fix.vel_e_m_s = -0.25F;
  fix.vel_d_m_s = 0.125F;
  px4_msgs::msg::VehicleOpticalFlowVel flow;
  flow.vel_ne = {0.5F, -0.25F};

  EXPECT_DOUBLE_EQ(gnss_from_msg(fix).north_mps, 0.5);
  EXPECT_DOUBLE_EQ(gnss_from_msg(fix).east_mps, -0.25);
  EXPECT_DOUBLE_EQ(gnss_from_msg(fix).down_mps, 0.125);
  EXPECT_DOUBLE_EQ(flow_from_msg(flow).north_mps, 0.5);
  EXPECT_DOUBLE_EQ(flow_from_msg(flow).east_mps, -0.25);
}

}  // namespace
}  // namespace quorum_common
