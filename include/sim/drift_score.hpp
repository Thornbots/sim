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

// What the drift scenarios require of a map backend. Kept apart from the suite so
// unit tests can show that a stalled or wrong backend fails.
#ifndef SIM__DRIFT_SCORE_HPP_
#define SIM__DRIFT_SCORE_HPP_

#include <algorithm>
#include <optional>
#include <string>

namespace sim::drift {

constexpr double kMaxTruthError = 0.40;  // m, map->root against gz
constexpr double kMaxSilenceS = 3.0;     // the backends answer several times a second in motion
constexpr double kJerkLeft = 0.7;        // at least 0.3 of a jerk is corrected within one leg
// m, the scenario's error with no jerk (0.214 at most over 96 legs, AMCL, 2026-12-25).
constexpr double kJerkFloor = 0.22;

// Why the backend counts as stalled at `now`, from the stamp of its newest pose; empty if it
// does not. The last map->nav_odom stays readable after its publisher dies, so it is no proof.
inline std::string backend_stall(std::optional<double> newest, double started, double now) {
  if (!newest || *newest <= started) return "the backend published no pose during the scenario";
  if (now - *newest > kMaxSilenceS) {
    return "the backend's newest pose is " + std::to_string(now - *newest) + " s old";
  }
  return "";
}

inline double jerk_limit(double jerk) {
  return std::min(kMaxTruthError, std::max(kJerkFloor, kJerkLeft * jerk));
}

}  // namespace sim::drift

#endif  // SIM__DRIFT_SCORE_HPP_
