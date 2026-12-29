// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

namespace sim {
// How far the bench scorer has got, for sim_clock to pace on. A tick counts once its
// aim (if sent) is handled and target/shooter truth (once seen) are within kMaxTruthLagNs.
// Topics arrive in any order; a later message releases earlier ticks so drops can't stall.
class AimProgress {
public:
  // target_driver publishes at 60 Hz (16.67 ms) into depth-10 queues (166.7 ms capacity).
  // 50 ms (~3 truth periods) exceeds one period + 2 ms clock step + 25 ms pacing window
  // (43.7 ms) so healthy streams never stall, while holding well below 166.7 ms overflow.
  static constexpr int64_t kMaxTruthLagNs = 50'000'000;

  // Each returns the newest tick now complete, if that moved.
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
}  // namespace sim
