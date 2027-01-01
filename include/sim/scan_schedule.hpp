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

#ifndef SIM__SCAN_SCHEDULE_HPP_
#define SIM__SCAN_SCHEDULE_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

namespace sim
{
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

  bool too_early(int64_t stamp_ns) const
  {
    return stamp_ns < earliest_ns_ && stamp_ns > earliest_ns_ - shortest_ns_ / 2;
  }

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
}
#endif
