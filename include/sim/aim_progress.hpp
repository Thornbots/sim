// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

namespace sim {
// Topics arrive in any order; a later message releases earlier ticks, so a drop can't stall.
class AimProgress {
public:
  // Above one truth period + clock step + pacing window (43.7 ms), so healthy streams never
  // stall; below what a depth-10 queue holds at 60 Hz (166.7 ms), so none overflows.
  static constexpr int64_t kMaxTruthLagNs = 50'000'000;

  std::optional<int64_t> on_tick(int64_t stamp_ns, bool aim_sent) {
    ticks_.push_back({stamp_ns, aim_sent});
    return complete();
  }
  std::optional<int64_t> on_aim(int64_t stamp_ns) {
    aim_ns_ = std::max(aim_ns_, stamp_ns);
    return complete();
  }
  std::optional<int64_t> on_truth(int64_t stamp_ns) {
    truth_ns_ = std::max(truth_ns_, stamp_ns);
    return complete();
  }
  std::optional<int64_t> on_shooter(int64_t stamp_ns) {
    shooter_ns_ = std::max(shooter_ns_, stamp_ns);
    return complete();
  }

private:
  static constexpr int64_t kUnset = std::numeric_limits<int64_t>::min();
  struct Tick {
    int64_t stamp_ns;
    bool aim_sent;
  };
  bool within_lag(int64_t stream_ns, int64_t tick_ns) const {
    return stream_ns == kUnset || tick_ns - stream_ns <= kMaxTruthLagNs;
  }
  std::optional<int64_t> complete() {
    std::optional<int64_t> done;
    while (!ticks_.empty()) {
      const auto &front = ticks_.front();
      if (!within_lag(truth_ns_, front.stamp_ns) ||
          !within_lag(shooter_ns_, front.stamp_ns) ||
          (front.aim_sent && aim_ns_ < front.stamp_ns)) {
        break;
      }
      done = front.stamp_ns;
      ticks_.pop_front();
    }
    return done;
  }
  std::deque<Tick> ticks_;
  int64_t aim_ns_ = kUnset;
  int64_t truth_ns_ = kUnset;
  int64_t shooter_ns_ = kUnset;
};
}
