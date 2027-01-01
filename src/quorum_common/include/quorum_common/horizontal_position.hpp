#ifndef QUORUM_COMMON__HORIZONTAL_POSITION_HPP_
#define QUORUM_COMMON__HORIZONTAL_POSITION_HPP_

#include <cassert>
#include <cmath>
#include <numbers>

#include "quorum_common/velocity_reference.hpp"

namespace quorum_common {

/// A GPS fix in WGS84, horizontal only
struct GeoPosition {
  double latitude_deg{};
  double longitude_deg{};
};

/// Metres north and east of a point, in the local tangent plane
struct PositionNe {
  double north_m{};
  double east_m{};
};

// Spherical earth, the same radius the injector's shift_lat_lon uses, so the two invert
constexpr double kEarthRadiusM = 6'371'000.0;

[[nodiscard]] constexpr double to_radians(double degrees)
{
  return degrees * std::numbers::pi / 180.0;
}

/// Small-angle conversion of a lat/lon delta to metres. Requires |from.latitude_deg| < 89
[[nodiscard]] inline PositionNe displacement_m(const GeoPosition& from, const GeoPosition& to)
{
  assert(std::abs(from.latitude_deg) < 89.0);

  const double delta_lat_rad = to_radians(to.latitude_deg - from.latitude_deg);
  const double delta_lon_rad = to_radians(to.longitude_deg - from.longitude_deg);

  const double north_m = delta_lat_rad * kEarthRadiusM;
  // The first latitude scales both, about 1 cm off over 300 m in Baylands
  const double east_m = delta_lon_rad * std::cos(to_radians(from.latitude_deg)) * kEarthRadiusM;

  return PositionNe{.north_m = north_m, .east_m = east_m};
}

[[nodiscard]] inline PositionNe integrate(const PositionNe& previous, const VelocityNe& velocity,
                                          double dt_s)
{
  assert(dt_s > 0.0);
  return PositionNe{
      .north_m = previous.north_m + velocity.north_mps * dt_s,
      .east_m = previous.east_m + velocity.east_mps * dt_s,
  };
}

}  // namespace quorum_common

#endif  // QUORUM_COMMON__HORIZONTAL_POSITION_HPP_
