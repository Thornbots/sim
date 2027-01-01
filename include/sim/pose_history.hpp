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

#ifndef SIM__POSE_HISTORY_HPP_
#define SIM__POSE_HISTORY_HPP_

#include "sim/combat.hpp"
#include <gz/msgs/pose_v.pb.h>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace sim::e2e {
using Matrix = Eigen::Matrix4d;

struct Pose {
  Matrix root;
  std::optional<Matrix> head;
};

class PoseHistory {
public:
  void add(const std::string &name, const gz::msgs::Pose_V &msg);
  std::optional<double> newest() const;
  std::optional<Pose> at(double t) const;

private:
  mutable std::mutex mutex_;
  std::deque<std::pair<double, Pose>> history_;
};
}

#endif
