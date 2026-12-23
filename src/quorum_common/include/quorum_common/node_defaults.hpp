#ifndef QUORUM_COMMON__NODE_DEFAULTS_HPP_
#define QUORUM_COMMON__NODE_DEFAULTS_HPP_

namespace quorum_common {

constexpr int kQueueDepth = 10;

constexpr int kLogThrottleMs = 1000;

// Five intervals of the 100 Hz imu
constexpr double kMaxGapS = 0.05;

// Five intervals of the 50 Hz attitude stream
constexpr double kMaxAttitudeAgeS = 0.1;

}  // namespace quorum_common

#endif  // QUORUM_COMMON__NODE_DEFAULTS_HPP_
