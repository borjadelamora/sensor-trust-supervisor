#include <gtest/gtest.h>

#include "quorum_common/imu_position.hpp"

namespace quorum_common {
namespace {

constexpr ImuPositionLimits kLimits{.max_gap_s = 0.1, .max_age_s = 0.3};
constexpr PositionNe kStart{.north_m = 10.0, .east_m = -2.0};
constexpr double kStartedAtS = 20.0;

TEST(ImuPosition, HoldsEachVelocityOverItsOwnInterval)
{
  ImuPosition imu(kLimits);
  imu.anchor(kStart, kStartedAtS);

  ASSERT_TRUE(imu.advance({.velocity = {.north_mps = 3.0, .east_mps = 1.0}, .time_s = 20.02}));
  ASSERT_TRUE(imu.advance({.velocity = {.north_mps = -1.0, .east_mps = 2.0}, .time_s = 20.07}));

  const std::expected<PositionNe, ReferenceError> position = imu.position(20.07);

  ASSERT_TRUE(position.has_value());
  EXPECT_NEAR(position->north_m, 10.01, 1e-9);
  EXPECT_NEAR(position->east_m, -1.88, 1e-9);
}

TEST(ImuPosition, HasNoPositionBeforeItsStart)
{
  ImuPosition imu(kLimits);

  EXPECT_EQ(imu.advance({.time_s = kStartedAtS}), std::unexpected(ReferenceError::kNoAnchor));
  EXPECT_EQ(imu.position(kStartedAtS), std::unexpected(ReferenceError::kNoAnchor));
}

TEST(ImuPosition, RefusesASampleThatDoesNotAdvance)
{
  ImuPosition imu(kLimits);
  imu.anchor(kStart, kStartedAtS);

  EXPECT_EQ(imu.advance({.time_s = kStartedAtS}), std::unexpected(ReferenceError::kNotAdvanced));
}

TEST(ImuPosition, StaysLostAfterAGap)
{
  ImuPosition imu(kLimits);
  imu.anchor(kStart, kStartedAtS);

  EXPECT_EQ(imu.position(20.11), std::unexpected(ReferenceError::kGap));
  EXPECT_EQ(imu.advance({.time_s = 20.11}), std::unexpected(ReferenceError::kGap));
  EXPECT_EQ(imu.advance({.time_s = 20.13}), std::unexpected(ReferenceError::kGap));
}

TEST(ImuPosition, ExpiresPastItsAge)
{
  ImuPosition imu(ImuPositionLimits{.max_gap_s = 0.1, .max_age_s = 0.05});
  imu.anchor(kStart, kStartedAtS);

  EXPECT_TRUE(imu.position(20.04).has_value());
  EXPECT_EQ(imu.position(20.06), std::unexpected(ReferenceError::kExpired));
  EXPECT_EQ(imu.advance({.time_s = 20.06}), std::unexpected(ReferenceError::kExpired));
}

}  // namespace
}  // namespace quorum_common
