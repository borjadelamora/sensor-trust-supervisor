#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "quorum_common/velocity_reference.hpp"

#include "quorum_arbiter/arbiter.hpp"

namespace quorum_arbiter {
namespace {

using quorum_common::VelocityNe;

constexpr ArbiterLimits kLimits{
    .thresholds = {.gnss_flow_mps = 1.0, .gnss_ref_mps = 1.0, .flow_ref_mps = 1.0},
    .trust_limits = {.debounce_s = 1.0, .ban_s = 2.0, .recover_s = 3.0},
    .reference_limits = {.max_gap_s = 0.05, .max_age_s = 10.0, .max_attitude_age_s = 0.1},
    .max_sample_age_s = 0.1};

// One interval of the 100 Hz imu
constexpr double kStepS = 0.01;

// Level hover reads gravity alone, so the reference holds its anchor exactly
constexpr quorum_common::AccelerationFrd kHover{.down_mps2 = -9.8};

constexpr VelocityNe kCruise{.north_mps = 1.0};

struct Inputs {
  VelocityNe gnss{kCruise};
  VelocityNe flow{kCruise};
  PerSensor<MonitorLevel> reports{MonitorLevel::kTrusted, MonitorLevel::kTrusted,
                                  MonitorLevel::kTrusted};
  bool gnss_live{true};
};

class Flight {
public:
  /// Feeds every input at the imu rate for duration_s and returns the last ruling
  std::optional<Ruling> fly(double duration_s, const Inputs& inputs)
  {
    std::optional<Ruling> ruling;
    const int steps = static_cast<int>(std::lround(duration_s / kStepS));

    for (int step = 0; step < steps; ++step) {
      time_s_ += kStepS;
      arbiter_.on_attitude({.attitude = {.w = 1.0}, .time_s = time_s_}, 0);
      if (inputs.gnss_live) {
        arbiter_.on_gnss(inputs.gnss);
      }
      arbiter_.on_flow(inputs.flow);
      for (const SensorId sensor : kSensors) {
        arbiter_.on_report(sensor, inputs.reports[sensor]);
      }
      static_cast<void>(arbiter_.on_imu({.acceleration = kHover, .time_s = time_s_}));
      ruling = arbiter_.rule();
    }

    return ruling;
  }

private:
  Arbiter arbiter_{kLimits};
  double time_s_{100.0};
};

TEST(Arbiter, RulesNothingUntilEveryInputHasArrived)
{
  Arbiter arbiter(kLimits);
  static_cast<void>(arbiter.on_imu({.acceleration = kHover, .time_s = 100.0}));
  arbiter.on_gnss(kCruise);
  arbiter.on_flow(kCruise);
  EXPECT_FALSE(arbiter.rule().has_value());

  for (const SensorId sensor : kSensors) {
    arbiter.on_report(sensor, MonitorLevel::kTrusted);
  }
  EXPECT_TRUE(arbiter.rule().has_value());
}

TEST(Arbiter, KeepsEverySensorTrustedWhileTheyAgree)
{
  Flight flight;
  const std::optional<Ruling> ruling = flight.fly(5.0, {});

  ASSERT_TRUE(ruling.has_value());
  EXPECT_EQ(ruling->vote_result.outcome, Outcome::kAgreement);
  EXPECT_EQ(ruling->levels,
            (PerSensor{TrustLevel::kTrusted, TrustLevel::kTrusted, TrustLevel::kTrusted}));
}

TEST(Arbiter, AccusesOnlyGnssWhenItLeavesFlowAndTheReference)
{
  Flight flight;
  static_cast<void>(flight.fly(1.0, {}));
  const std::optional<Ruling> ruling = flight.fly(1.5, {.gnss = {.north_mps = 3.0}});

  ASSERT_TRUE(ruling.has_value());
  EXPECT_EQ(ruling->vote_result.outcome, Outcome::kAccused);
  EXPECT_EQ(ruling->vote_result.accused, (PerSensor{true, false, false}));
  EXPECT_EQ(ruling->levels[SensorId::kGnss], TrustLevel::kSuspect);
  EXPECT_EQ(ruling->levels[SensorId::kFlow], TrustLevel::kTrusted);
}

TEST(Arbiter, SuspectsOnlyFlowWhenItLeavesGnssAndTheReference)
{
  Flight flight;
  static_cast<void>(flight.fly(1.0, {}));
  const std::optional<Ruling> ruling = flight.fly(1.5, {.flow = {.north_mps = 3.0}});

  ASSERT_TRUE(ruling.has_value());
  EXPECT_EQ(ruling->levels,
            (PerSensor{TrustLevel::kTrusted, TrustLevel::kSuspect, TrustLevel::kTrusted}));
}

TEST(Arbiter, AccusesBothWhenTheyDisagreeWithoutAReference)
{
  Flight flight;
  const std::optional<Ruling> ruling = flight.fly(0.5, {.gnss = {.north_mps = 3.0}});

  ASSERT_TRUE(ruling.has_value());
  EXPECT_FALSE(ruling->residuals.gnss_ref_mps.has_value());
  EXPECT_EQ(ruling->vote_result.outcome, Outcome::kUnattributed);
  EXPECT_EQ(ruling->vote_result.accused, (PerSensor{true, true, false}));
}

TEST(Arbiter, CountsAStaleInputAsSilence)
{
  Flight flight;
  static_cast<void>(flight.fly(1.0, {}));
  const std::optional<Ruling> ruling = flight.fly(0.5, {.gnss_live = false});

  ASSERT_TRUE(ruling.has_value());
  EXPECT_EQ(ruling->evidence,
            (PerSensor{Evidence::kSilent, Evidence::kCleared, Evidence::kCleared}));
}

TEST(Arbiter, LetsAMonitorAccuseItsSensorWhenTheVoteAgrees)
{
  Flight flight;
  Inputs inputs;
  inputs.reports[SensorId::kCamera] = MonitorLevel::kSuspect;
  const std::optional<Ruling> ruling = flight.fly(1.0, inputs);

  ASSERT_TRUE(ruling.has_value());
  EXPECT_EQ(ruling->vote_result.outcome, Outcome::kAgreement);
  EXPECT_EQ(ruling->evidence,
            (PerSensor{Evidence::kCleared, Evidence::kCleared, Evidence::kAccused}));
}

// Debounce 1 s and ban 2, so GNSS is banned well inside 3.5 of lying
TEST(Arbiter, StopsABannedGnssMeasuringGapsAgainstFlow)
{
  Flight flight;
  static_cast<void>(flight.fly(1.0, {}));
  const std::optional<Ruling> ruling = flight.fly(3.5, {.gnss = {.north_mps = 3.0}});

  ASSERT_TRUE(ruling.has_value());
  EXPECT_EQ(ruling->levels[SensorId::kGnss], TrustLevel::kBanned);
  EXPECT_FALSE(ruling->residuals.gnss_flow_mps.has_value());
  EXPECT_FALSE(ruling->residuals.gnss_ref_mps.has_value());
  EXPECT_EQ(ruling->levels[SensorId::kFlow], TrustLevel::kTrusted);
}

// Anchored at 1.0 m/s; GNSS and flow then agree at 1.5, a 0.5 gap that must not move it
TEST(Arbiter, HoldsItsAnchorWhileTheReferenceIsValid)
{
  Flight flight;
  static_cast<void>(flight.fly(1.0, {}));
  const std::optional<Ruling> ruling =
      flight.fly(1.0, {.gnss = {.north_mps = 1.5}, .flow = {.north_mps = 1.5}});

  ASSERT_TRUE(ruling.has_value());
  ASSERT_TRUE(ruling->residuals.gnss_ref_mps.has_value());
  EXPECT_NEAR(*ruling->residuals.gnss_ref_mps, 0.5, 1e-9);
}

}  // namespace
}  // namespace quorum_arbiter
