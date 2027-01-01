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
