#ifndef QUORUM_COMMON__IMU_POSITION_HPP_
#define QUORUM_COMMON__IMU_POSITION_HPP_

#include <cassert>
#include <expected>
#include <optional>

#include "quorum_common/horizontal_position.hpp"
#include "quorum_common/velocity_reference.hpp"

namespace quorum_common {

struct ImuPositionLimits {
  double max_gap_s{};
  double max_age_s{};
};

struct ImuVelocitySample {
  VelocityNe velocity{};
  double time_s{};
};

class ImuPosition final {
public:
  explicit ImuPosition(ImuPositionLimits limits) : limits_(limits)
  {
    assert(limits.max_gap_s > 0.0);
    assert(limits.max_age_s > 0.0);
  }

  /// Called once per flight, with @p position in metres from the point GPS is measured from
  void anchor(PositionNe position, double time_s)
  {
    assert(time_s > 0.0);
    assert(!estimate_.has_value());

    estimate_ = Estimate{.position = position, .start_s = time_s, .updated_at_s = time_s};
  }

  [[nodiscard]] std::expected<PositionNe, ReferenceError> advance(
      const ImuVelocitySample& imu_sample)
  {
    if (!estimate_) {
      return std::unexpected(ReferenceError::kNoAnchor);
    }

    if (imu_sample.time_s - estimate_->start_s > limits_.max_age_s) {
      return std::unexpected(ReferenceError::kExpired);
    }

    const double dt_s = imu_sample.time_s - estimate_->updated_at_s;

    if (dt_s <= 0.0) {
      return std::unexpected(ReferenceError::kNotAdvanced);
    }

    if (dt_s > limits_.max_gap_s) {
      return std::unexpected(ReferenceError::kGap);
    }

    const PositionNe new_position = integrate(estimate_->position, imu_sample.velocity, dt_s);

    estimate_->position = new_position;
    estimate_->updated_at_s = imu_sample.time_s;

    return new_position;
  }

  [[nodiscard]] std::expected<PositionNe, ReferenceError> position(double now_s) const
  {
    if (!estimate_) {
      return std::unexpected(ReferenceError::kNoAnchor);
    }

    if (now_s - estimate_->start_s > limits_.max_age_s) {
      return std::unexpected(ReferenceError::kExpired);
    }

    if (now_s - estimate_->updated_at_s > limits_.max_gap_s) {
      return std::unexpected(ReferenceError::kGap);
    }

    return estimate_->position;
  }

private:
  struct Estimate {
    PositionNe position{};
    double start_s{};
    double updated_at_s{};
  };

  ImuPositionLimits limits_;
  std::optional<Estimate> estimate_;
};

}  // namespace quorum_common

#endif  // QUORUM_COMMON__IMU_POSITION_HPP_
