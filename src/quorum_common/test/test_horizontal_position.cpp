#include <gtest/gtest.h>

#include "quorum_common/horizontal_position.hpp"

namespace quorum_common {
namespace {

// Baylands' origin, the world every recorded flight starts from
constexpr GeoPosition kBase{37.412173071650805, -121.998878727967};

TEST(DisplacementM, ConvertsADegreeDeltaToMetresOnBothAxes)
{
  EXPECT_NEAR(displacement_m(kBase, {kBase.latitude_deg + 0.001, kBase.longitude_deg}).north_m,
              111.1949, 1e-3);
  EXPECT_NEAR(displacement_m(kBase, {kBase.latitude_deg, kBase.longitude_deg + 0.001}).east_m,
              88.3205, 1e-3);
}

}  // namespace
}  // namespace quorum_common
