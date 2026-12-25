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

#ifndef SIM__JERK_OFFSET_HPP_
#define SIM__JERK_OFFSET_HPP_

#include <cmath>
#include <cstdint>
#include <optional>

namespace sim {

// Finds the first odometry sample taken after a teleport by (dx, dy), so the
// offset that hides the move starts exactly there. Samples from before it may
// still be queued when Gazebo confirms the request, and the reply carries no
// sim time, so the sample itself tells: it is at the destination, not near the
// sample before it.
class JerkOffset {
public:
  void start(double x, double y, double dx, double dy) {
    pending_ = Pending{x, y, x + dx, y + dy, std::nullopt};
  }
  void clear() { pending_.reset(); }
  bool pending() const { return pending_.has_value(); }

  // Feed every sample in order; true once, for the first one after the teleport.
  bool landed(int64_t stamp_ns, double x, double y) {
    if (!pending_) return false;
    auto &p = *pending_;
    if (!p.first_ns) p.first_ns = stamp_ns;
    // A jerk smaller than the motion between samples can hide in it. A confirmed
    // teleport lands on the next step, so it is long done after kSettled.
    if (std::hypot(x - p.to_x, y - p.to_y) < std::hypot(x - p.last_x, y - p.last_y) ||
        stamp_ns - *p.first_ns >= kSettledNs) {
      pending_.reset();
      return true;
    }
    p.last_x = x;
    p.last_y = y;
    return false;
  }

private:
  static constexpr int64_t kSettledNs = 1'000'000'000;
  struct Pending {
    double last_x, last_y, to_x, to_y;
    std::optional<int64_t> first_ns;
  };
  std::optional<Pending> pending_;
};

}  // namespace sim
#endif  // SIM__JERK_OFFSET_HPP_
