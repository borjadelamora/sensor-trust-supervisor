#ifndef QUORUM_COMMON__ALTITUDE_HPP_
#define QUORUM_COMMON__ALTITUDE_HPP_

namespace quorum_common {

[[nodiscard]] constexpr double height_above_start_m(double start_msl_m, double now_msl_m)
{
  return now_msl_m - start_msl_m;
}

}  // namespace quorum_common

#endif  // QUORUM_COMMON__ALTITUDE_HPP_
