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
#ifndef SIM__MCB_SENSORS_HPP_
#define SIM__MCB_SENSORS_HPP_
#include <array>
#include <deque>
#include <optional>

namespace sim {
class BootTranslation {
public:
  void observe(double x, double y) {
    if (!origin_) origin_ = std::array<double, 2>{x, y};
  }
  std::array<double, 2> relative(double x, double y) const {
    return {x - origin_.value()[0], y - origin_.value()[1]};
  }
private:
  std::optional<std::array<double, 2>> origin_;
};

class McbImuDelay {
public:
  std::array<double, 2> sample(double yaw, double rate) {
    samples_.push_back({yaw, rate});
    if (samples_.size() > 9) samples_.pop_front();
    return samples_.front();
  }
private:
  std::deque<std::array<double, 2>> samples_;
};
}
#endif
