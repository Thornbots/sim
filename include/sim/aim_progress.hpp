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
// target truth, shooter truth, and (if one was sent) aim up to that stamp are handled.
// Topics arrive in any order; a later message releases earlier ticks so drops can't stall.
class AimProgress {
public:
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
  struct Tick {
    int64_t stamp_ns;
    bool aim_sent;
  };
  std::optional<int64_t> complete() {
    std::optional<int64_t> done;
    while (!ticks_.empty()) {
      const auto &front = ticks_.front();
      if (truth_ns_ < front.stamp_ns || shooter_ns_ < front.stamp_ns ||
          (front.aim_sent && aim_ns_ < front.stamp_ns)) {
        break;
      }
      done = front.stamp_ns;
      ticks_.pop_front();
    }
    return done;
  }
  std::deque<Tick> ticks_;
  int64_t aim_ns_ = std::numeric_limits<int64_t>::min();
  int64_t truth_ns_ = std::numeric_limits<int64_t>::min();
  int64_t shooter_ns_ = std::numeric_limits<int64_t>::min();
};
}  // namespace sim
