#ifndef QUORUM_MONITORS__TRUST_PUBLISHING_HPP_
#define QUORUM_MONITORS__TRUST_PUBLISHING_HPP_

#include <cassert>
#include <cstdint>
#include <cstdlib>

#include "quorum_msgs/msg/trust_report.hpp"

#include "quorum_monitors/debounce.hpp"

namespace quorum_monitors {

[[nodiscard]] constexpr uint8_t level_constant(TrustLevel level)
{
  switch (level) {
    case TrustLevel::kTrusted:
      return quorum_msgs::msg::TrustReport::LEVEL_TRUSTED;

    case TrustLevel::kSuspect:
      return quorum_msgs::msg::TrustReport::LEVEL_SUSPECT;
  }

  assert(false);
  std::abort();
}

static_assert(level_constant(TrustLevel::kTrusted) != level_constant(TrustLevel::kSuspect));

/// Holds the level last seen, so a node logs the transitions and not every sample
class LevelTransitions final {
public:
  [[nodiscard]] bool changed(TrustLevel level) noexcept
  {
    if (level == held_) {
      return false;
    }

    held_ = level;
    return true;
  }

private:
  TrustLevel held_{TrustLevel::kTrusted};
};

}  // namespace quorum_monitors

#endif  // QUORUM_MONITORS__TRUST_PUBLISHING_HPP_
