#include <gtest/gtest.h>

#include "quorum_common/baro_velocity.hpp"

namespace quorum_common {
namespace {

using Velocity = std::expected<double, ReferenceError>;

constexpr BaroVelocityLimits kLimits{.min_span_s = 1.0, .max_gap_s = 2.0};
constexpr BaroHeightSample kFirst{.altitude_msl_m = 10.0, .time_s = 20.0};

TEST(BaroVelocity, IsNegativeInAClimbAndPositiveInADescent)
{
  BaroVelocity baro(kLimits);
  EXPECT_EQ(baro.advance(kFirst), std::unexpected(ReferenceError::kNoAnchor));

  EXPECT_EQ(baro.advance({.altitude_msl_m = 10.5, .time_s = 21.0}), Velocity{-0.5});
  EXPECT_EQ(baro.advance({.altitude_msl_m = 10.0, .time_s = 23.0}), Velocity{0.25});
}

TEST(BaroVelocity, KeepsTheOldHeightUntilTheSpanHasPassed)
{
  BaroVelocity baro(kLimits);
  EXPECT_EQ(baro.advance(kFirst), std::unexpected(ReferenceError::kNoAnchor));

  EXPECT_EQ(baro.advance({.altitude_msl_m = 10.25, .time_s = 20.5}),
            std::unexpected(ReferenceError::kNotAdvanced));
  EXPECT_EQ(baro.advance({.altitude_msl_m = 10.5, .time_s = 21.0}), Velocity{-0.5});
}

TEST(BaroVelocity, HoldsTheLastSpeedUntilItIsTooOld)
{
  BaroVelocity baro(kLimits);
  EXPECT_EQ(baro.advance(kFirst), std::unexpected(ReferenceError::kNoAnchor));
  EXPECT_EQ(baro.velocity(20.0), std::unexpected(ReferenceError::kNoAnchor));

  EXPECT_EQ(baro.advance({.altitude_msl_m = 10.5, .time_s = 21.0}), Velocity{-0.5});
  EXPECT_EQ(baro.velocity(23.0), Velocity{-0.5});
  EXPECT_EQ(baro.velocity(23.25), std::unexpected(ReferenceError::kGap));
}

TEST(BaroVelocity, StartsAgainAfterAGap)
{
  BaroVelocity baro(kLimits);
  EXPECT_EQ(baro.advance(kFirst), std::unexpected(ReferenceError::kNoAnchor));
  EXPECT_EQ(baro.advance({.altitude_msl_m = 10.5, .time_s = 21.0}), Velocity{-0.5});

  EXPECT_EQ(baro.advance({.altitude_msl_m = 20.0, .time_s = 29.0}),
            std::unexpected(ReferenceError::kGap));
  EXPECT_EQ(baro.velocity(29.0), std::unexpected(ReferenceError::kNoAnchor));
  EXPECT_EQ(baro.advance({.altitude_msl_m = 19.0, .time_s = 30.0}), Velocity{1.0});
}

}  // namespace
}  // namespace quorum_common
