#include <gtest/gtest.h>

#include "quorum_common/flow_position.hpp"

namespace quorum_common {
namespace {

constexpr FlowPositionLimits kLimits{.max_gap_s = 0.1};
constexpr PositionNe kStart{.north_m = 10.0, .east_m = -2.0};
constexpr double kStartedAtS = 20.0;

TEST(FlowPosition, HoldsEachVelocityOverItsOwnInterval)
{
  FlowPosition flow(kLimits);
  flow.anchor(kStart, kStartedAtS);

  ASSERT_TRUE(flow.advance({.velocity = {.north_mps = 3.0, .east_mps = 1.0}, .time_s = 20.02}));
  ASSERT_TRUE(flow.advance({.velocity = {.north_mps = -1.0, .east_mps = 2.0}, .time_s = 20.07}));

  const std::expected<PositionNe, ReferenceError> position = flow.position(20.07);

  ASSERT_TRUE(position.has_value());
  EXPECT_NEAR(position->north_m, 10.01, 1e-9);
  EXPECT_NEAR(position->east_m, -1.88, 1e-9);
}

TEST(FlowPosition, HasNoPositionBeforeItsStart)
{
  FlowPosition flow(kLimits);

  EXPECT_EQ(flow.advance({.time_s = kStartedAtS}), std::unexpected(ReferenceError::kNoAnchor));
  EXPECT_EQ(flow.position(kStartedAtS), std::unexpected(ReferenceError::kNoAnchor));
}

TEST(FlowPosition, RefusesASampleThatDoesNotAdvance)
{
  FlowPosition flow(kLimits);
  flow.anchor(kStart, kStartedAtS);

  EXPECT_EQ(flow.advance({.time_s = kStartedAtS}), std::unexpected(ReferenceError::kNotAdvanced));
}

TEST(FlowPosition, StaysLostAfterAGap)
{
  FlowPosition flow(kLimits);
  flow.anchor(kStart, kStartedAtS);

  EXPECT_TRUE(flow.position(20.09).has_value());
  EXPECT_EQ(flow.position(20.11), std::unexpected(ReferenceError::kGap));

  EXPECT_EQ(flow.advance({.time_s = 23.00}), std::unexpected(ReferenceError::kGap));
  EXPECT_EQ(flow.advance({.time_s = 23.02}), std::unexpected(ReferenceError::kGap));
  EXPECT_EQ(flow.position(23.02), std::unexpected(ReferenceError::kGap));
}

}  // namespace
}  // namespace quorum_common
