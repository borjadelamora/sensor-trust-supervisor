#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "quorum_replay/level_changes.hpp"

using quorum_arbiter::SensorId;
using quorum_msgs::msg::TrustState;
using quorum_replay::flight_time_s;
using quorum_replay::level_changes;
using quorum_replay::LevelChange;

constexpr uint8_t kTrusted = TrustState::LEVEL_TRUSTED;
constexpr uint8_t kSuspect = TrustState::LEVEL_SUSPECT;
constexpr uint8_t kBanned = TrustState::LEVEL_BANNED;

TrustState state(uint32_t stamp_ns, uint8_t gnss, uint8_t flow)
{
  TrustState message;
  message.stamp.nanosec = stamp_ns;
  message.level = {gnss, flow, kTrusted};
  return message;
}

TEST(LevelChanges, ListsEachSensorOnlyWhenItsLevelMoves)
{
  const std::vector<TrustState> states{state(1, kTrusted, kTrusted), state(2, kSuspect, kTrusted),
                                       state(3, kTrusted, kSuspect), state(4, kTrusted, kSuspect),
                                       state(5, kTrusted, kBanned)};
  const std::vector<LevelChange> expected{{SensorId::kGnss, kSuspect, 2},
                                          {SensorId::kGnss, kTrusted, 3},
                                          {SensorId::kFlow, kSuspect, 3},
                                          {SensorId::kFlow, kBanned, 5}};
  EXPECT_EQ(level_changes(states), expected);
}

TEST(LevelChanges, ListsABanHeldFromTheFirstState)
{
  const std::vector<LevelChange> expected{{SensorId::kFlow, kBanned, 1}};
  EXPECT_EQ(level_changes({state(1, kTrusted, kBanned)}), expected);
}

TEST(FlightTime, CountsAStampJumpAsOneMessage)
{
  EXPECT_DOUBLE_EQ(flight_time_s({0, 10'000'000, 8'600'000'000, 8'610'000'000}, 8'610'000'000),
                   0.03);
}

TEST(FlightTime, TakesTheNextMessageWhenTheStampIsMissing)
{
  EXPECT_DOUBLE_EQ(flight_time_s({0, 10'000'000, 30'000'000}, 20'000'000), 0.02);
}
