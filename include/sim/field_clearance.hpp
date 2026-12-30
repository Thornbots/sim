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

#ifndef SIM__FIELD_CLEARANCE_HPP_
#define SIM__FIELD_CLEARANCE_HPP_

#include <Eigen/Core>

#include <array>
#include <limits>
#include <string>
#include <vector>

namespace sim::field
{
// m, not 0: physics holds touching bodies near zero overlap, and samples miss brief hits.
constexpr double kContactMargin = 0.01;

double point_segment(
  const Eigen::Vector2d & p, const Eigen::Vector2d & a, const Eigen::Vector2d & b);

struct Clearance
{
  double distance = std::numeric_limits<double>::infinity();
  Eigen::Vector2d wall = Eigen::Vector2d::Zero();
};

class ClearanceMap
{
public:
  explicit ClearanceMap(const std::string & share);
  // root: chassis pose in the world.
  Clearance clearance(const Eigen::Matrix4d & root) const;

  void add_planning_map(const std::string & file, const std::string & team);
  bool in_zone(const Eigen::Matrix4d & root) const;

private:
  std::vector<Eigen::Vector2d> hull(const Eigen::Matrix4d & root) const;

  std::vector<Eigen::Vector3d> footprint_;
  std::vector<std::array<Eigen::Vector2d, 3>> walls_, zones_;
};
}

#endif
