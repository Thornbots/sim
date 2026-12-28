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

#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

namespace sim {
// How far a reader of the aim stand-in has got, for sim_clock to pace on. A tick that sent
// an aim counts once that aim, or a later one, has been handled; a tick without one counts
// at once. The two topics arrive in either order. DDS drops the oldest of a full queue, so
// a lost aim always has a later one behind it: it can't hold the clock, and stays missing.
class AimProgress {
public:
  // Each returns the newest tick now complete, if that moved.
  std::optional<int64_t> on_tick(int64_t stamp_ns, bool aim_sent) {
    ticks_.push_back({stamp_ns, aim_sent});
    return complete();
  }
  std::optional<int64_t> on_aim(int64_t stamp_ns) {
    aim_ns_ = stamp_ns;
    return complete();
  }

private:
  struct Tick {
    int64_t stamp_ns;
    bool aim_sent;
  };
  std::optional<int64_t> complete() {
    std::optional<int64_t> done;
    while (!ticks_.empty() && (!ticks_.front().aim_sent || aim_ns_ >= ticks_.front().stamp_ns)) {
      done = ticks_.front().stamp_ns;
      ticks_.pop_front();
    }
    return done;
  }
  std::deque<Tick> ticks_;
  int64_t aim_ns_ = std::numeric_limits<int64_t>::min();
};
}  // namespace sim
