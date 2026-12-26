#ifndef QUORUM_ARBITER__PER_SENSOR_HPP_
#define QUORUM_ARBITER__PER_SENSOR_HPP_

#include <algorithm>
#include <array>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <string_view>
#include <utility>

namespace quorum_arbiter {

/// Sensor id for each of the measurements
enum class SensorId : std::size_t { kGnss, kFlow, kCamera };

/// Number of sensors
constexpr std::size_t kSensorCount{3};

constexpr std::array<SensorId, kSensorCount> kSensors{SensorId::kGnss, SensorId::kFlow,
                                                      SensorId::kCamera};

static_assert(std::to_underlying(SensorId::kCamera) + 1 == kSensorCount);

// Strictly rising, so each sensor is listed once
static_assert(std::ranges::adjacent_find(kSensors, std::ranges::greater_equal{}) == kSensors.end());

[[nodiscard]] constexpr std::string_view to_string(SensorId sensor_id)
{
  switch (sensor_id) {
    case SensorId::kGnss:
      return "Gnss";

    case SensorId::kFlow:
      return "Flow";

    case SensorId::kCamera:
      return "Camera";
  }

  assert(false);
  std::abort();
}

/// One value per sensor which is looked up by SensorId
template <std::copyable T>
class PerSensor final {
public:
  constexpr PerSensor(T gnss, T flow, T camera)
      : values_{std::move(gnss), std::move(flow), std::move(camera)}
  {
    static_assert(kSensorCount == 3);

    // The array is filled by position so ids must match position
    static_assert(std::to_underlying(SensorId::kGnss) == 0);
    static_assert(std::to_underlying(SensorId::kFlow) == 1);
    static_assert(std::to_underlying(SensorId::kCamera) == 2);
  }

  [[nodiscard]] constexpr T& operator[](const SensorId sensor_id)
  {
    assert(std::to_underlying(sensor_id) < kSensorCount);
    return values_[std::to_underlying(sensor_id)];
  }

  [[nodiscard]] constexpr const T& operator[](const SensorId sensor_id) const
  {
    assert(std::to_underlying(sensor_id) < kSensorCount);
    return values_[std::to_underlying(sensor_id)];
  }

  [[nodiscard]] bool operator==(const PerSensor& per_sensor) const = default;

private:
  std::array<T, kSensorCount> values_;
};

}  // namespace quorum_arbiter

#endif  // QUORUM_ARBITER__PER_SENSOR_HPP_
