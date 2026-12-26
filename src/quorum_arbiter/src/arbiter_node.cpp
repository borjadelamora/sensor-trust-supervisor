#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <expected>
#include <limits>
#include <memory>
#include <optional>
#include <string_view>
#include <utility>

#include "builtin_interfaces/msg/time.hpp"
#include "px4_msgs/msg/sensor_combined.hpp"
#include "px4_msgs/msg/sensor_gps.hpp"
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "px4_msgs/msg/vehicle_optical_flow_vel.hpp"
#include "quorum_msgs/msg/trust_report.hpp"
#include "quorum_msgs/msg/trust_state.hpp"
#include "rclcpp/rclcpp.hpp"

#include "quorum_common/node_defaults.hpp"
#include "quorum_common/px4_conversions.hpp"
#include "quorum_common/px4_time.hpp"
#include "quorum_common/velocity_reference.hpp"

#include "quorum_arbiter/arbiter.hpp"

namespace quorum_arbiter {

using quorum_common::attitude_from_msg;
using quorum_common::flow_from_msg;
using quorum_common::gnss_from_msg;
using quorum_common::imu_from_msg;
using quorum_common::kLogThrottleMs;
using quorum_common::kMaxAttitudeAgeS;
using quorum_common::kMaxGapS;
using quorum_common::kQueueDepth;
using quorum_common::ReferenceError;
using quorum_common::stamp_from_micros;
using quorum_common::stamped;
using quorum_common::VelocityNe;
using quorum_common::VelocityNed;

// Above the 1.54 m/s 99th percentile between GPS and flow on two clean flights, provisional
constexpr double kGnssFlowThresholdMps = 2.0;

// Above the reference's sustained drift on 26 of 27 clean flights, see EXP-20261223-001
constexpr double kGnssRefThresholdMps = 2.5;
constexpr double kFlowRefThresholdMps = 2.5;

// The sustain period of the velocity monitors, provisional
constexpr double kDebounceS = 2.0;

// Time a suspect sensor stays accused before the ban, provisional
constexpr double kBanS = 3.0;

// Time a suspect sensor stays cleared before it is trusted again, provisional
constexpr double kRecoverS = 3.0;

// How long the reference is held before it is anchored again, see ADR-0008
constexpr double kMaxAgeS = 10.0;

// Three intervals of the 30 Hz GPS stream, the slowest of the inputs
constexpr double kMaxSampleAgeS = 0.1;

[[nodiscard]] constexpr uint8_t level_constant(TrustLevel level)
{
  switch (level) {
    case TrustLevel::kTrusted:
      return quorum_msgs::msg::TrustState::LEVEL_TRUSTED;

    case TrustLevel::kSuspect:
      return quorum_msgs::msg::TrustState::LEVEL_SUSPECT;

    case TrustLevel::kBanned:
      return quorum_msgs::msg::TrustState::LEVEL_BANNED;
  }

  assert(false);
  std::abort();
}

static_assert(level_constant(TrustLevel::kTrusted) != level_constant(TrustLevel::kSuspect) &&
              level_constant(TrustLevel::kTrusted) != level_constant(TrustLevel::kBanned) &&
              level_constant(TrustLevel::kSuspect) != level_constant(TrustLevel::kBanned));

[[nodiscard]] constexpr uint8_t evidence_constant(Evidence evidence)
{
  switch (evidence) {
    case Evidence::kAccused:
      return quorum_msgs::msg::TrustState::EVIDENCE_ACCUSED;

    case Evidence::kCleared:
      return quorum_msgs::msg::TrustState::EVIDENCE_CLEARED;

    case Evidence::kSilent:
      return quorum_msgs::msg::TrustState::EVIDENCE_SILENT;
  }

  assert(false);
  std::abort();
}

static_assert(evidence_constant(Evidence::kAccused) != evidence_constant(Evidence::kCleared) &&
              evidence_constant(Evidence::kAccused) != evidence_constant(Evidence::kSilent) &&
              evidence_constant(Evidence::kCleared) != evidence_constant(Evidence::kSilent));

[[nodiscard]] constexpr uint8_t outcome_constant(Outcome outcome)
{
  switch (outcome) {
    case Outcome::kAgreement:
      return quorum_msgs::msg::TrustState::OUTCOME_AGREEMENT;

    case Outcome::kUnattributed:
      return quorum_msgs::msg::TrustState::OUTCOME_UNATTRIBUTED;

    case Outcome::kAccused:
      return quorum_msgs::msg::TrustState::OUTCOME_ACCUSED;
  }

  assert(false);
  std::abort();
}

static_assert(outcome_constant(Outcome::kAgreement) != outcome_constant(Outcome::kUnattributed) &&
              outcome_constant(Outcome::kAgreement) != outcome_constant(Outcome::kAccused) &&
              outcome_constant(Outcome::kUnattributed) != outcome_constant(Outcome::kAccused));

[[nodiscard]] constexpr std::size_t sensor_constant(SensorId sensor_id)
{
  static_assert(kSensorCount == 3);

  // The message is indexed by its own constants so ids must match them
  static_assert(std::to_underlying(SensorId::kGnss) == quorum_msgs::msg::TrustState::SENSOR_GNSS);
  static_assert(std::to_underlying(SensorId::kFlow) == quorum_msgs::msg::TrustState::SENSOR_FLOW);
  static_assert(std::to_underlying(SensorId::kCamera) ==
                quorum_msgs::msg::TrustState::SENSOR_CAMERA);

  return std::to_underlying(sensor_id);
}

class ArbiterNode final : public rclcpp::Node {
public:
  ArbiterNode()
      : Node("arbiter"),
        arbiter_(ArbiterLimits{
            .thresholds{.gnss_flow_mps = kGnssFlowThresholdMps,
                        .gnss_ref_mps = kGnssRefThresholdMps,
                        .flow_ref_mps = kFlowRefThresholdMps},
            .trust_limits{.debounce_s = kDebounceS, .ban_s = kBanS, .recover_s = kRecoverS},
            .reference_limits{.max_gap_s = kMaxGapS,
                              .max_age_s = kMaxAgeS,
                              .max_attitude_age_s = kMaxAttitudeAgeS},
            .max_sample_age_s = kMaxSampleAgeS})
  {
    trust_state_publisher_ =
        this->create_publisher<quorum_msgs::msg::TrustState>("/quorum/trust_state", kQueueDepth);

    gnss_trust_subscription_ = this->create_subscription<quorum_msgs::msg::TrustReport>(
        "/quorum/trust/gnss", kQueueDepth,
        [this](const quorum_msgs::msg::TrustReport& msg) { on_report(SensorId::kGnss, msg); });

    flow_trust_subscription_ = this->create_subscription<quorum_msgs::msg::TrustReport>(
        "/quorum/trust/flow", kQueueDepth,
        [this](const quorum_msgs::msg::TrustReport& msg) { on_report(SensorId::kFlow, msg); });

    camera_trust_subscription_ = this->create_subscription<quorum_msgs::msg::TrustReport>(
        "/quorum/trust/camera", kQueueDepth,
        [this](const quorum_msgs::msg::TrustReport& msg) { on_report(SensorId::kCamera, msg); });

    gnss_subscription_ = this->create_subscription<px4_msgs::msg::SensorGps>(
        "/quorum/vehicle_gps_position", rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::SensorGps& msg) { on_gnss(msg); });

    flow_subscription_ = this->create_subscription<px4_msgs::msg::VehicleOpticalFlowVel>(
        "/quorum/vehicle_optical_flow_vel", rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleOpticalFlowVel& msg) { on_flow(msg); });

    imu_subscription_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
        "/quorum/sensor_combined", rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::SensorCombined& msg) { on_imu(msg); });

    attitude_subscription_ = this->create_subscription<px4_msgs::msg::VehicleAttitude>(
        "/quorum/vehicle_attitude", rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleAttitude& msg) { on_attitude(msg); });
  }

private:
  void on_report(SensorId sensor_id, const quorum_msgs::msg::TrustReport& msg)
  {
    arbiter_.on_report(sensor_id, msg.level == quorum_msgs::msg::TrustReport::LEVEL_TRUSTED
                                      ? MonitorLevel::kTrusted
                                      : MonitorLevel::kSuspect);
  }

  void on_attitude(const px4_msgs::msg::VehicleAttitude& msg)
  {
    if (!stamped(*this, msg.timestamp)) {
      return;
    }

    arbiter_.on_attitude(attitude_from_msg(msg), msg.quat_reset_counter);
  }

  void on_imu(const px4_msgs::msg::SensorCombined& msg)
  {
    if (!stamped(*this, msg.timestamp)) {
      return;
    }

    const std::expected<VelocityNed, ReferenceError> result = arbiter_.on_imu(imu_from_msg(msg));

    // No anchor is normal until GNSS and flow agree, so it is not reported
    if (!result.has_value() && result.error() != ReferenceError::kNoAnchor &&
        result.error() != ReferenceError::kNoAttitude) {
      const std::string_view reason = to_string(result.error());
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "imu sample rejected: %.*s",
                           static_cast<int>(reason.size()), reason.data());
    }

    const std::optional<Ruling> ruling = arbiter_.rule();

    if (!ruling.has_value()) {
      return;
    }

    publish_trust_state(*ruling, stamp_from_micros(msg.timestamp));
    report_changes(ruling->levels);
  }

  void on_gnss(const px4_msgs::msg::SensorGps& msg)
  {
    if (!stamped(*this, msg.timestamp)) {
      return;
    }

    if (!msg.vel_ned_valid) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                           "gps fix carries no velocity");
      return;
    }

    const VelocityNed velocity = gnss_from_msg(msg);
    arbiter_.on_gnss(VelocityNe{.north_mps = velocity.north_mps, .east_mps = velocity.east_mps});
  }

  void on_flow(const px4_msgs::msg::VehicleOpticalFlowVel& msg)
  {
    if (!stamped(*this, msg.timestamp)) {
      return;
    }

    arbiter_.on_flow(flow_from_msg(msg));
  }

  void publish_trust_state(const Ruling& ruling, const builtin_interfaces::msg::Time& stamp)
  {
    quorum_msgs::msg::TrustState message;

    message.stamp = stamp;

    static_assert(message.level.size() == kSensorCount);
    static_assert(message.evidence.size() == kSensorCount);
    static_assert(message.accused.size() == kSensorCount);

    for (const SensorId sensor_id : kSensors) {
      const std::size_t i = sensor_constant(sensor_id);

      message.level[i] = level_constant(ruling.levels[sensor_id]);
      message.evidence[i] = evidence_constant(ruling.evidence[sensor_id]);
      message.accused[i] = ruling.vote_result.accused[sensor_id];
    }

    message.outcome = outcome_constant(ruling.vote_result.outcome);
    message.margin_mps = ruling.vote_result.margin_mps;

    constexpr double kEmpty = std::numeric_limits<double>::quiet_NaN();
    message.residual_gnss_flow_mps = ruling.residuals.gnss_flow_mps.value_or(kEmpty);
    message.residual_gnss_ref_mps = ruling.residuals.gnss_ref_mps.value_or(kEmpty);
    message.residual_flow_ref_mps = ruling.residuals.flow_ref_mps.value_or(kEmpty);

    trust_state_publisher_->publish(message);
  }

  // Every change of trust is worth a line, so this one is not throttled
  void report_changes(const PerSensor<TrustLevel>& levels)
  {
    for (const SensorId sensor_id : kSensors) {
      if (levels[sensor_id] == reported_levels_[sensor_id]) {
        continue;
      }

      const std::string_view sensor = to_string(sensor_id);
      const std::string_view level = to_string(levels[sensor_id]);
      RCLCPP_WARN(get_logger(), "%.*s %.*s", static_cast<int>(sensor.size()), sensor.data(),
                  static_cast<int>(level.size()), level.data());
    }

    reported_levels_ = levels;
  }

  Arbiter arbiter_;
  PerSensor<TrustLevel> reported_levels_{TrustLevel::kTrusted, TrustLevel::kTrusted,
                                         TrustLevel::kTrusted};

  rclcpp::Publisher<quorum_msgs::msg::TrustState>::SharedPtr trust_state_publisher_;

  rclcpp::Subscription<quorum_msgs::msg::TrustReport>::SharedPtr gnss_trust_subscription_;
  rclcpp::Subscription<quorum_msgs::msg::TrustReport>::SharedPtr flow_trust_subscription_;
  rclcpp::Subscription<quorum_msgs::msg::TrustReport>::SharedPtr camera_trust_subscription_;
  rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr gnss_subscription_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOpticalFlowVel>::SharedPtr flow_subscription_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_subscription_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_subscription_;
};

}  // namespace quorum_arbiter

int main(int argc, char* argv[])
{
  try {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<quorum_arbiter::ArbiterNode>();

    rclcpp::spin(node);
    rclcpp::shutdown();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("arbiter"), "fatal: %s", e.what());
    return 1;
  }
  return 0;
}
