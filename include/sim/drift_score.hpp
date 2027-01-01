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
