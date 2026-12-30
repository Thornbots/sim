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

#ifndef SIM__SCAN_SCHEDULE_HPP_
#define SIM__SCAN_SCHEDULE_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

namespace sim
{
// When gz may stamp a sensor's next sample. gz samples on physics steps, so a period that is
// not a whole number of steps is stamped either rounded down or rounded up after the previous
// sample; which one depends on the gz-sensors version. The first expected sample is the
// first multiple of the period at or after `start_ns`, rounded up to a step. The window is at
// most one step wide, so a lost sample never fits: the one after it throws.
class ScanSchedule
{
public:
  ScanSchedule(int64_t period_ns, int64_t start_ns, int64_t step_ns)
  : shortest_ns_(step_ns > 0 ? period_ns / step_ns * step_ns : 0),
    longest_ns_(step_ns > 0 ? (period_ns + step_ns - 1) / step_ns * step_ns : 0)
  {
    if (shortest_ns_ <= 0 || start_ns < 0) {
      throw std::invalid_argument("a scan schedule needs a period of at least one step");
    }
    int64_t t = period_ns;
    while ((t + step_ns - 1) / step_ns * step_ns < start_ns) {t += period_ns;}
    earliest_ns_ = latest_ns_ = (t + step_ns - 1) / step_ns * step_ns;
  }

  int64_t earliest_ns() const {return earliest_ns_;}
  int64_t latest_ns() const {return latest_ns_;}

  // Newer than the previous sample, yet before the expected one could be: off the schedule.
  // Waiting cannot help, because the expected stamp will not come.
  bool too_early(int64_t stamp_ns) const
  {
    return stamp_ns < earliest_ns_ && stamp_ns > earliest_ns_ - shortest_ns_ / 2;
  }

  // The sample stamped `stamp_ns` is the expected one; expect the next. Throws if it is not.
  void accept(int64_t stamp_ns)
  {
    if (stamp_ns < earliest_ns_ || stamp_ns > latest_ns_) {
      throw std::runtime_error("scan stamped " + std::to_string(stamp_ns) + " ns, expected " +
              std::to_string(earliest_ns_) + " to " + std::to_string(latest_ns_) +
              " ns: a scan was lost or is off the lidar's rate or phase");
    }
    earliest_ns_ = stamp_ns + shortest_ns_;
    latest_ns_ = stamp_ns + longest_ns_;
  }

  // Accept, in order, every sample at least `lag_ns` old at `hold_ns` and return its entry of
  // `answers` (keyed by stamp). Nothing, with no state change, while one that may be due has
  // not answered: whether it is due is known only from its stamp. Throws as accept() does.
  template<typename Answer>
  std::optional<std::map<int64_t, Answer>> take_due(
    const std::map<int64_t, Answer> & answers, int64_t hold_ns, int64_t lag_ns)
  {
    ScanSchedule next = *this;
    std::map<int64_t, Answer> due;
    auto answer = answers.begin();
    while (next.earliest_ns_ + lag_ns <= hold_ns) {
      if (answer == answers.end()) {return std::nullopt;}
      ScanSchedule after = next;
      after.accept(answer->first);
      if (answer->first + lag_ns > hold_ns) {break;}
      next = after;
      due.insert(*answer++);
    }
    *this = next;
    return due;
  }

private:
  int64_t shortest_ns_, longest_ns_, earliest_ns_ = 0, latest_ns_ = 0;
};
}  // namespace sim
#endif  // SIM__SCAN_SCHEDULE_HPP_
