#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "px4_msgs/msg/sensor_combined.hpp"
#include "px4_msgs/msg/sensor_gps.hpp"
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "px4_msgs/msg/vehicle_optical_flow_vel.hpp"
#include "quorum_msgs/msg/trust_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "quorum_common/node_defaults.hpp"
#include "quorum_common/px4_conversions.hpp"

#include "quorum_arbiter/arbiter_node.hpp"
#include "quorum_monitors/camera_monitor_node.hpp"
#include "quorum_monitors/flow_monitor_node.hpp"
#include "quorum_monitors/gnss_monitor_node.hpp"

#include "quorum_replay/level_changes.hpp"

constexpr const char* kGnssTopic = "/quorum/vehicle_gps_position";
constexpr const char* kImuTopic = "/quorum/sensor_combined";
constexpr const char* kAttitudeTopic = "/quorum/vehicle_attitude";
constexpr const char* kFlowTopic = "/quorum/vehicle_optical_flow_vel";
constexpr const char* kCameraTopic = "/quorum/flow_image";
constexpr const char* kTrustStateTopic = "/quorum/trust_state";

struct ReplayResult {
  std::vector<quorum_msgs::msg::TrustState> recorded;
  std::vector<quorum_msgs::msg::TrustState> replayed;
  std::vector<int64_t> imu_stamps_ns;
};

struct Mismatch {
  quorum_msgs::msg::TrustState recorded;
  quorum_msgs::msg::TrustState replayed;
};

struct CompareResult {
  std::size_t matching{};
  std::vector<Mismatch> different;
  std::size_t recorded_only{};
  std::size_t replayed_only{};
};

struct NodeLimits {
  quorum_monitors::DebounceLimits gnss_debounce_limits{};
  quorum_common::ReferenceLimits gnss_reference_limits{};
  quorum_monitors::DebounceLimits flow_debounce_limits{};
  quorum_common::ReferenceLimits flow_reference_limits{};
  quorum_arbiter::ArbiterLimits arbiter_limits{};
};

[[nodiscard]] std::map<std::string, std::size_t> count_messages(const std::filesystem::path& bag)
{
  rosbag2_cpp::Reader reader;

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag;
  reader.open(storage_options);

  std::map<std::string, std::size_t> message_counts{};

  while (reader.has_next()) {
    const rosbag2_storage::SerializedBagMessageSharedPtr msg = reader.read_next();

    message_counts[msg->topic_name]++;
  }

  return message_counts;
}

[[nodiscard]] std::optional<std::string_view> missing_topic(
    const std::map<std::string, std::size_t>& message_counts)
{
  for (const char* const topic :
       {kGnssTopic, kImuTopic, kAttitudeTopic, kFlowTopic, kCameraTopic}) {
    if (!message_counts.contains(topic)) {
      return topic;
    }
  }

  return std::nullopt;
}

template <typename T>
[[nodiscard]] T msg_from_bytes(const rclcpp::SerializedMessage& msg)
{
  rclcpp::Serialization<T> serialization;
  T ros_msg{};
  serialization.deserialize_message(&msg, &ros_msg);

  return ros_msg;
}

[[nodiscard]] ReplayResult replay_recording(const std::filesystem::path& bag,
                                            const NodeLimits& node_limits)
{
  const auto node = std::make_shared<rclcpp::Node>("replay");
  const auto gnss_monitor = std::make_shared<quorum_monitors::GnssMonitorNode>(
      node_limits.gnss_reference_limits, node_limits.gnss_debounce_limits);
  const auto flow_monitor = std::make_shared<quorum_monitors::FlowMonitorNode>(
      node_limits.flow_reference_limits, node_limits.flow_debounce_limits);
  const auto camera_monitor = std::make_shared<quorum_monitors::CameraMonitorNode>();
  const auto arbiter = std::make_shared<quorum_arbiter::ArbiterNode>(node_limits.arbiter_limits);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(gnss_monitor);
  executor.add_node(flow_monitor);
  executor.add_node(camera_monitor);
  executor.add_node(arbiter);

  rclcpp::Publisher<px4_msgs::msg::SensorGps>::SharedPtr gnss_publisher =
      node->create_publisher<px4_msgs::msg::SensorGps>(kGnssTopic, quorum_common::kQueueDepth);

  rclcpp::Publisher<px4_msgs::msg::SensorCombined>::SharedPtr imu_publisher =
      node->create_publisher<px4_msgs::msg::SensorCombined>(kImuTopic, quorum_common::kQueueDepth);

  rclcpp::Publisher<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_publisher =
      node->create_publisher<px4_msgs::msg::VehicleAttitude>(kAttitudeTopic,
                                                             quorum_common::kQueueDepth);

  rclcpp::Publisher<px4_msgs::msg::VehicleOpticalFlowVel>::SharedPtr flow_publisher =
      node->create_publisher<px4_msgs::msg::VehicleOpticalFlowVel>(kFlowTopic,
                                                                   quorum_common::kQueueDepth);

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr camera_publisher =
      node->create_publisher<sensor_msgs::msg::Image>(kCameraTopic, quorum_common::kQueueDepth);

  std::vector<quorum_msgs::msg::TrustState> recorded;
  std::vector<quorum_msgs::msg::TrustState> replayed;
  std::vector<int64_t> imu_stamps_ns;

  rclcpp::Subscription<quorum_msgs::msg::TrustState>::SharedPtr trust_state_subscription =
      node->create_subscription<quorum_msgs::msg::TrustState>(
          kTrustStateTopic, quorum_common::kQueueDepth,
          [&replayed](const quorum_msgs::msg::TrustState& msg) { replayed.push_back(msg); });

  rosbag2_cpp::Reader reader;

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag;
  reader.open(storage_options);

  while (reader.has_next()) {
    const rosbag2_storage::SerializedBagMessageSharedPtr msg = reader.read_next();

    const std::string& topic = msg->topic_name;
    const rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);

    if (topic == kGnssTopic) {
      gnss_publisher->publish(msg_from_bytes<px4_msgs::msg::SensorGps>(serialized_msg));
    } else if (topic == kImuTopic) {
      const auto imu = msg_from_bytes<px4_msgs::msg::SensorCombined>(serialized_msg);
      imu_stamps_ns.push_back(
          rclcpp::Time{quorum_common::stamp_from_micros(imu.timestamp)}.nanoseconds());
      imu_publisher->publish(imu);
    } else if (topic == kAttitudeTopic) {
      attitude_publisher->publish(msg_from_bytes<px4_msgs::msg::VehicleAttitude>(serialized_msg));
    } else if (topic == kFlowTopic) {
      flow_publisher->publish(msg_from_bytes<px4_msgs::msg::VehicleOpticalFlowVel>(serialized_msg));
    } else if (topic == kCameraTopic) {
      camera_publisher->publish(msg_from_bytes<sensor_msgs::msg::Image>(serialized_msg));
    } else if (topic == kTrustStateTopic) {
      recorded.push_back(msg_from_bytes<quorum_msgs::msg::TrustState>(serialized_msg));
    }

    // Zero runs until nothing is waiting
    executor.spin_all(std::chrono::seconds{0});
  }

  return ReplayResult{.recorded = recorded, .replayed = replayed, .imu_stamps_ns = imu_stamps_ns};
}

[[nodiscard]] CompareResult compare_states(const ReplayResult& result)
{
  CompareResult comparison;
  std::map<int64_t, quorum_msgs::msg::TrustState> replayed_by_stamp;

  for (const quorum_msgs::msg::TrustState& replayed : result.replayed) {
    replayed_by_stamp[rclcpp::Time{replayed.stamp}.nanoseconds()] = replayed;
  }

  for (const quorum_msgs::msg::TrustState& recorded : result.recorded) {
    const int64_t stamp_ns = rclcpp::Time{recorded.stamp}.nanoseconds();
    const auto it = replayed_by_stamp.find(stamp_ns);
    if (it != replayed_by_stamp.end()) {
      const quorum_msgs::msg::TrustState& replayed = it->second;
      if (replayed.level != recorded.level || replayed.evidence != recorded.evidence ||
          replayed.accused != recorded.accused || replayed.outcome != recorded.outcome) {
        comparison.different.push_back(Mismatch{.recorded = recorded, .replayed = replayed});
      } else {
        comparison.matching++;
      }
    } else {
      comparison.recorded_only++;
    }
  }

  comparison.replayed_only =
      result.replayed.size() - comparison.different.size() - comparison.matching;

  return comparison;
}

[[nodiscard]] std::optional<NodeLimits> extract_limits(std::string_view type)
{
  // The first limits, see EXP-20261223-001
  if (type == "old") {
    return NodeLimits{
        .gnss_debounce_limits{.threshold = 2.0, .sustain_s = 2.0},
        .gnss_reference_limits{.max_gap_s = 0.05, .max_age_s = 10.0, .max_attitude_age_s = 0.1},
        .flow_debounce_limits{.threshold = 1.0, .sustain_s = 2.0},
        .flow_reference_limits{.max_gap_s = 0.05, .max_age_s = 10.0, .max_attitude_age_s = 0.1},
        .arbiter_limits{
            .thresholds{.gnss_flow_mps = 2.0, .gnss_ref_mps = 2.0, .flow_ref_mps = 2.0},
            .trust_limits{.debounce_s = 2.0, .ban_s = 3.0, .recover_s = 3.0},
            .reference_limits{.max_gap_s = 0.05, .max_age_s = 10.0, .max_attitude_age_s = 0.1},
            .max_sample_age_s = 0.1}};
  }

  if (type == "today") {
    return NodeLimits{.gnss_debounce_limits = quorum_monitors::GnssMonitorNode::kDebounceLimits,
                      .gnss_reference_limits = quorum_monitors::GnssMonitorNode::kReferenceLimits,
                      .flow_debounce_limits = quorum_monitors::FlowMonitorNode::kDebounceLimits,
                      .flow_reference_limits = quorum_monitors::FlowMonitorNode::kReferenceLimits,
                      .arbiter_limits = quorum_arbiter::ArbiterNode::kArbiterLimits};
  }

  return std::nullopt;
}

[[nodiscard]] std::string_view level_name(uint8_t level)
{
  switch (level) {
    case quorum_msgs::msg::TrustState::LEVEL_TRUSTED:
      return "Trusted";

    case quorum_msgs::msg::TrustState::LEVEL_SUSPECT:
      return "Suspect";

    case quorum_msgs::msg::TrustState::LEVEL_BANNED:
      return "Banned";

    default:
      return "unknown level";
  }
}

void print_level_changes(const std::vector<quorum_msgs::msg::TrustState>& states,
                         const std::vector<int64_t>& imu_stamps_ns)
{
  if (states.empty()) {
    std::cout << "  no trust states\n";
    return;
  }

  const std::vector<quorum_replay::LevelChange> changes = quorum_replay::level_changes(states);
  if (changes.empty()) {
    std::cout << "  trusted throughout\n";
  }

  for (const quorum_replay::LevelChange& change : changes) {
    std::cout << "  " << to_string(change.sensor) << ' ' << level_name(change.level) << " at "
              << std::fixed << std::setprecision(1)
              << quorum_replay::flight_time_s(imu_stamps_ns, change.stamp_ns) << " s\n";
  }
}

int main(int argc, char** argv)
{
  if (argc != 3) {
    std::cerr << "Usage: " << argv[0] << " <bag> <old|today>" << std::endl;
    return 1;
  }

  try {
    const std::optional<NodeLimits> node_limits = extract_limits(argv[2]);

    if (!node_limits.has_value()) {
      std::cerr << "unknown limits: " << argv[2] << '\n';
      return 1;
    }

    const std::map<std::string, std::size_t> message_counts = count_messages(argv[1]);
    for (const auto& [topic, count] : message_counts) {
      std::cout << "topic: " << topic << " has count: " << count << '\n';
    }

    const std::optional<std::string_view> missing = missing_topic(message_counts);

    if (missing.has_value()) {
      std::cerr << "cannot judge " << argv[1] << ": it holds no " << *missing << '\n';
      return 1;
    }

    rclcpp::init(argc, argv);
    const ReplayResult result = replay_recording(argv[1], *node_limits);
    std::cout << "trust states recorded: " << result.recorded.size()
              << ", replayed: " << result.replayed.size() << '\n';

    rclcpp::shutdown();

    const CompareResult comparison = compare_states(result);
    std::cout << "matching: " << comparison.matching
              << ", different: " << comparison.different.size()
              << ", recorded only: " << comparison.recorded_only
              << ", replayed only: " << comparison.replayed_only << '\n';

    std::cout << "in flight:\n";
    print_level_changes(result.recorded, result.imu_stamps_ns);
    std::cout << "in the replay:\n";
    print_level_changes(result.replayed, result.imu_stamps_ns);
  } catch (const std::exception& e) {
    std::cerr << "cannot replay " << argv[1] << ": " << e.what() << '\n';
    return 1;
  }

  return 0;
}
