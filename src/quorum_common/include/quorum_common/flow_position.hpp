#ifndef QUORUM_COMMON__FLOW_POSITION_HPP_
#define QUORUM_COMMON__FLOW_POSITION_HPP_

#include <cassert>
#include <expected>
#include <optional>

#include "quorum_common/horizontal_position.hpp"
#include "quorum_common/velocity_reference.hpp"

namespace quorum_common {

struct FlowPositionLimits {
  double max_gap_s{};
};

[[nodiscard]] inline PositionNe integrate(const PositionNe& previous, const VelocityNe& velocity,
                                          double dt_s)
{
  assert(dt_s > 0.0);
  return PositionNe{
      .north_m = previous.north_m + velocity.north_mps * dt_s,
      .east_m = previous.east_m + velocity.east_mps * dt_s,
  };
}

class FlowPosition final {
public:
  explicit FlowPosition(FlowPositionLimits limits) : limits_(limits)
  {
    assert(limits.max_gap_s > 0.0);
  }

  /// Called once per flight, with @p position in metres from the point GPS is measured from
  void anchor(PositionNe position, double time_s)
  {
    assert(time_s > 0.0);
    assert(!estimate_.has_value());

    estimate_ = Estimate{.position = position, .updated_at_s = time_s};
  }

  [[nodiscard]] std::expected<PositionNe, ReferenceError> advance(const FlowSample& flow_sample)
  {
    if (!estimate_) {
      return std::unexpected(ReferenceError::kNoAnchor);
    }

    const double dt_s = flow_sample.time_s - estimate_->updated_at_s;

    if (dt_s <= 0.0) {
      return std::unexpected(ReferenceError::kNotAdvanced);
    }

    if (dt_s > limits_.max_gap_s) {
      return std::unexpected(ReferenceError::kGap);
    }

    const PositionNe new_position = integrate(estimate_->position, flow_sample.velocity, dt_s);

    estimate_->position = new_position;
    estimate_->updated_at_s = flow_sample.time_s;

    return new_position;
  }

  [[nodiscard]] std::expected<PositionNe, ReferenceError> position(double now_s) const
  {
    if (!estimate_) {
      return std::unexpected(ReferenceError::kNoAnchor);
    }

    if (now_s - estimate_->updated_at_s > limits_.max_gap_s) {
      return std::unexpected(ReferenceError::kGap);
    }

    return estimate_->position;
  }

private:
  struct Estimate {
    PositionNe position{};
    double updated_at_s{};
  };

  FlowPositionLimits limits_;
  std::optional<Estimate> estimate_;
};

}  // namespace quorum_common

#endif  // QUORUM_COMMON__FLOW_POSITION_HPP_
