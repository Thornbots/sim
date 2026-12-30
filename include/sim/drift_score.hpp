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

#ifndef SIM__DRIFT_SCORE_HPP_
#define SIM__DRIFT_SCORE_HPP_

#include <algorithm>
#include <optional>
#include <string>

namespace sim::drift {

constexpr double kMaxTruthError = 0.40;  // m, map->root against gz
constexpr double kMaxSilenceS = 3.0;
constexpr double kJerkLeft = 0.7;        // fraction of a jerk left after one leg
// m, just above the scenario's error with no jerk.
constexpr double kJerkFloor = 0.22;

// map->nav_odom stays readable after its publisher dies; only a fresh pose proves it alive.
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

}

#endif
