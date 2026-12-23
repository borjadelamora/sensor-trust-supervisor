#ifndef QUORUM_ARBITER__ARBITER_HPP_
#define QUORUM_ARBITER__ARBITER_HPP_

#include <array>
#include <cassert>
#include <cstdint>
#include <expected>
#include <optional>
#include <utility>

#include "quorum_common/velocity_reference.hpp"

#include "quorum_arbiter/inertial_clock.hpp"
#include "quorum_arbiter/trust_state.hpp"
#include "quorum_arbiter/vote.hpp"

namespace quorum_arbiter {

/// Level carried by a monitor's latest report
enum class MonitorLevel { kTrusted, kSuspect };

/// Limits fixed for the flight
struct ArbiterLimits {
  Thresholds thresholds{};
  TrustLimits trust_limits{};
  quorum_common::ReferenceLimits reference_limits{};
  double max_sample_age_s{};
};

struct Ruling {
  Residuals residuals{};
  VoteResult vote_result{};
  std::array<Evidence, kSensorCount> evidence{};
  std::array<TrustLevel, kSensorCount> levels{};
};

/// Decides each sensor's trust level from the velocities and the monitor reports
class Arbiter final {
public:
  explicit Arbiter(ArbiterLimits limits)
      : reference_(limits.reference_limits),
        clock_(limits.reference_limits.max_gap_s),
        trust_states_{TrustState{limits.trust_limits}, TrustState{limits.trust_limits},
                      TrustState{limits.trust_limits}},
        thresholds_{limits.thresholds},
        max_sample_age_s_{limits.max_sample_age_s}
  {
    assert(limits.max_sample_age_s > 0.0);
  }

  void on_attitude(const quorum_common::AttitudeSample& attitude, uint8_t reset_count)
  {
    reference_.on_attitude(attitude, reset_count);
  }

  [[nodiscard]] std::expected<quorum_common::VelocityNed, quorum_common::ReferenceError> on_imu(
      const quorum_common::ImuSample& imu)
  {
    clock_.advance(imu.time_s);
    imu_stamp_s_ = imu.time_s;
    return reference_.on_imu(imu);
  }

  void on_gnss(quorum_common::VelocityNe velocity)
  {
    gnss_ = Measurement{.velocity = velocity, .arrival_time_s = clock_.now_s()};
  }

  void on_flow(quorum_common::VelocityNe velocity)
  {
    flow_ = Measurement{.velocity = velocity, .arrival_time_s = clock_.now_s()};
  }

  void on_report(SensorId sensor, MonitorLevel level)
  {
    reports_[std::to_underlying(sensor)] = Report{.level = level, .arrival_time_s = clock_.now_s()};
  }

  /// Runs one decision cycle, or returns nothing until every input has arrived
  [[nodiscard]] std::optional<Ruling> rule()
  {
    if (!has_all_inputs()) {
      return std::nullopt;
    }

    const Residuals gaps = residuals(current_levels());

    const VoteResult vote_result = vote(gaps, thresholds_);

    std::array<Evidence, kSensorCount> sensor_evidence{};

    for (const SensorId sensor_id : kSensors) {
      const Evidence evidence_result = evidence(sensor_id, vote_result);
      const std::size_t index = std::to_underlying(sensor_id);
      sensor_evidence[index] = evidence_result;
      trust_states_[index].advance(evidence_result, clock_.now_s());
    }

    anchor_if_agreed(vote_result, sensor_evidence);

    return Ruling{.residuals = gaps,
                  .vote_result = vote_result,
                  .evidence = sensor_evidence,
                  .levels = current_levels()};
  }

private:
  [[nodiscard]] std::array<TrustLevel, kSensorCount> current_levels() const
  {
    std::array<TrustLevel, kSensorCount> levels{};

    for (std::size_t i = 0; i < kSensorCount; i++) {
      levels[i] = trust_states_[i].level();
    }

    return levels;
  }

  [[nodiscard]] bool has_all_inputs() const
  {
    for (const std::optional<Report>& report : reports_) {
      if (!report.has_value()) {
        return false;
      }
    }
    return gnss_.has_value() && flow_.has_value() && imu_stamp_s_.has_value();
  }

  [[nodiscard]] bool fresh(double arrival_time_s) const
  {
    return clock_.now_s() - arrival_time_s <= max_sample_age_s_;
  }

  [[nodiscard]] Residuals residuals(const std::array<TrustLevel, kSensorCount>& trust_level) const
  {
    assert(gnss_.has_value() && flow_.has_value() && imu_stamp_s_.has_value());

    const Measurement gnss = *gnss_;
    const Measurement flow = *flow_;
    const bool gnss_valid = fresh(gnss.arrival_time_s) &&
                            trust_level[std::to_underlying(SensorId::kGnss)] != TrustLevel::kBanned;
    const bool flow_valid = fresh(flow.arrival_time_s) &&
                            trust_level[std::to_underlying(SensorId::kFlow)] != TrustLevel::kBanned;
    const std::expected<quorum_common::VelocityNed, quorum_common::ReferenceError>
        reference_velocity = reference_.velocity(*imu_stamp_s_);

    Residuals residuals;

    if (gnss_valid && flow_valid) {
      residuals.gnss_flow_mps =
          quorum_common::horizontal_residual_mps(gnss.velocity, flow.velocity);
    }
    if (gnss_valid && reference_velocity.has_value()) {
      residuals.gnss_ref_mps =
          quorum_common::horizontal_residual_mps(gnss.velocity, *reference_velocity);
    }
    if (flow_valid && reference_velocity.has_value()) {
      residuals.flow_ref_mps =
          quorum_common::horizontal_residual_mps(flow.velocity, *reference_velocity);
    }

    return residuals;
  }

  [[nodiscard]] Evidence evidence(const SensorId sensor_id, const VoteResult& vote_result) const
  {
    assert(has_all_inputs());

    const std::size_t index = std::to_underlying(sensor_id);

    const std::optional<Report>& report = reports_[index];

    if (!fresh(report->arrival_time_s)) {
      return Evidence::kSilent;
    }

    if (sensor_id == SensorId::kGnss && !fresh(gnss_->arrival_time_s)) {
      return Evidence::kSilent;
    }

    if (sensor_id == SensorId::kFlow && !fresh(flow_->arrival_time_s)) {
      return Evidence::kSilent;
    }

    if (report->level == MonitorLevel::kTrusted && !vote_result.accused[index]) {
      return Evidence::kCleared;
    }

    return Evidence::kAccused;
  }

  void anchor_if_agreed(const VoteResult& vote_result,
                        const std::array<Evidence, kSensorCount>& sensor_evidence)
  {
    assert(has_all_inputs());

    const std::size_t gnss_index = std::to_underlying(SensorId::kGnss);
    const std::size_t flow_index = std::to_underlying(SensorId::kFlow);

    // Only an invalid reference is re-anchored, so a drift shared by GNSS and flow cannot move it
    if (reference_.velocity(*imu_stamp_s_).has_value()) {
      return;
    }

    if (sensor_evidence[gnss_index] != Evidence::kCleared ||
        sensor_evidence[flow_index] != Evidence::kCleared ||
        vote_result.outcome != Outcome::kAgreement ||
        trust_states_[gnss_index].level() != TrustLevel::kTrusted ||
        trust_states_[flow_index].level() != TrustLevel::kTrusted) {
      return;
    }

    const quorum_common::VelocityNe gnss_velocity = gnss_->velocity;
    const quorum_common::VelocityNe flow_velocity = flow_->velocity;
    const quorum_common::VelocityNed average_velocity{
        .north_mps = (gnss_velocity.north_mps + flow_velocity.north_mps) / 2.0,
        .east_mps = (gnss_velocity.east_mps + flow_velocity.east_mps) / 2.0,
        .down_mps = 0.0};

    reference_.anchor(average_velocity, *imu_stamp_s_);
  }

  struct Report {
    MonitorLevel level{};
    double arrival_time_s{};
  };

  struct Measurement {
    quorum_common::VelocityNe velocity{};
    double arrival_time_s{};
  };

  quorum_common::ReferenceFeed reference_;
  InertialClock clock_;
  std::array<TrustState, kSensorCount> trust_states_;
  Thresholds thresholds_;
  double max_sample_age_s_{};

  std::optional<Measurement> gnss_;
  std::optional<Measurement> flow_;

  std::array<std::optional<Report>, kSensorCount> reports_;
  std::optional<double> imu_stamp_s_;
};

}  // namespace quorum_arbiter

#endif  // QUORUM_ARBITER__ARBITER_HPP_
