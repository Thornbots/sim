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

#ifndef SIM__PUSH_CHECK_HPP_
#define SIM__PUSH_CHECK_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace sim
{
// A measurement no older than `limit_s`; a stamp from the future is wrong too.
inline bool fresh(double age_s, double limit_s)
{
  return age_s >= -1e-6 && age_s <= limit_s + 1e-6;
}

// The heading and map errors from one push until the robot drives, sampled every `period_s`.
// A sample counts only with both errors measured. At most 1 in 20 may be missing, and never
// more than 2 in a row: at the carry's 0.4 m/s that hides 0.06 m of travel.
class PushCheck
{
public:
  static constexpr double kCoverage = 0.95;
  static constexpr int kGapPeriods = 3;

  PushCheck(double begin_s, double period_s)
  : begin_(begin_s), end_(begin_s), last_(begin_s), period_(period_s) {}

  void add(double t, std::optional<double> heading, std::optional<double> map)
  {
    end_ = t;
    if ((heading && !std::isfinite(*heading)) || (map && !std::isfinite(*map))) {
      ++non_finite_;
      return;
    }
    if (!heading || !map) {return;}
    ++valid_;
    gap_ = std::max(gap_, t - last_);
    last_ = t;
    heading_ = std::max(heading_, std::abs(*heading));
    map_ = std::max(map_, std::abs(*map));
  }

  // Sets the end when the last ticks gave no sample at all.
  void finish(double t) {end_ = std::max(end_, t);}

  int expected() const {return static_cast<int>(std::lround((end_ - begin_) / period_));}
  int valid() const {return valid_;}
  int non_finite() const {return non_finite_;}
  double longest_gap() const {return std::max(gap_, end_ - last_);}
  double max_heading() const {return heading_;}
  double max_map() const {return map_;}

  // Why this push can't be accepted; empty when it can.
  std::vector<std::string> failures(double heading_limit, double map_limit) const
  {
    std::vector<std::string> out;
    if (non_finite_) {out.push_back(std::to_string(non_finite_) + " non-finite errors");}
    if (valid_ == 0 || valid_ < kCoverage * expected()) {
      out.push_back(
        "only " + std::to_string(valid_) + " of " + std::to_string(expected()) +
        " samples measured both errors");
    }
    if (longest_gap() > kGapPeriods * period_ + 1e-6) {
      out.push_back("no measurement for " + std::to_string(longest_gap()) + " s");
    }
    if (heading_ > heading_limit) {
      out.push_back("the MCB's heading was wrong by " + std::to_string(heading_) + " rad");
    }
    if (map_ > map_limit) {
      out.push_back("localization was wrong by " + std::to_string(map_) + " m");
    }
    return out;
  }

private:
  double begin_, end_, last_, period_;
  int valid_ = 0, non_finite_ = 0;
  double gap_ = 0, heading_ = 0, map_ = 0;
};
}  // namespace sim

#endif  // SIM__PUSH_CHECK_HPP_
