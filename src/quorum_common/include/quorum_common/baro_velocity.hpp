#ifndef QUORUM_COMMON__BARO_VELOCITY_HPP_
#define QUORUM_COMMON__BARO_VELOCITY_HPP_

#include <cassert>
#include <expected>
#include <optional>

#include "quorum_common/velocity_reference.hpp"

namespace quorum_common {

struct BaroVelocityLimits {
  double min_span_s{};
  double max_gap_s{};
};

struct BaroHeightSample {
  double altitude_msl_m{};
  double time_s{};
};

class BaroVelocity final {
public:
  explicit BaroVelocity(BaroVelocityLimits limits) : limits_(limits)
  {
    assert(limits.min_span_s > 0.0);
    assert(limits.max_gap_s > limits.min_span_s);
  }

  [[nodiscard]] std::expected<double, ReferenceError> advance(const BaroHeightSample& baro_sample)
  {
    if (!estimate_) {
      start_from(baro_sample);
      return std::unexpected(ReferenceError::kNoAnchor);
    }

    const double dt_s = baro_sample.time_s - estimate_->updated_at_s;

    if (dt_s < limits_.min_span_s) {
      return std::unexpected(ReferenceError::kNotAdvanced);
    }

    if (dt_s > limits_.max_gap_s) {
      start_from(baro_sample);
      return std::unexpected(ReferenceError::kGap);
    }

    const double new_velocity = (estimate_->altitude_msl_m - baro_sample.altitude_msl_m) / dt_s;

    estimate_ = Estimate{.altitude_msl_m = baro_sample.altitude_msl_m,
                         .updated_at_s = baro_sample.time_s,
                         .down_mps = new_velocity};

    return new_velocity;
  }

  [[nodiscard]] std::expected<double, ReferenceError> velocity(double now_s) const
  {
    if (!estimate_ || !estimate_->down_mps) {
      return std::unexpected(ReferenceError::kNoAnchor);
    }

    if (now_s - estimate_->updated_at_s > limits_.max_gap_s) {
      return std::unexpected(ReferenceError::kGap);
    }

    return *estimate_->down_mps;
  }

private:
  struct Estimate {
    double altitude_msl_m{};
    double updated_at_s{};
    std::optional<double> down_mps;
  };

  void start_from(const BaroHeightSample& baro_sample)
  {
    estimate_ = Estimate{.altitude_msl_m = baro_sample.altitude_msl_m,
                         .updated_at_s = baro_sample.time_s,
                         .down_mps = std::nullopt};
  }

  BaroVelocityLimits limits_;
  std::optional<Estimate> estimate_;
};

}  // namespace quorum_common

#endif  // QUORUM_COMMON__BARO_VELOCITY_HPP_
