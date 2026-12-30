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
// Closer than this counts as contact: physics holds touching bodies near zero overlap, and a
// brief hit between samples still leaves the footprint this close at one of them.
constexpr double kContactMargin = 0.01;

double point_segment(
  const Eigen::Vector2d & p, const Eigen::Vector2d & a, const Eigen::Vector2d & b);

struct Clearance
{
  double distance = std::numeric_limits<double>::infinity();
  Eigen::Vector2d wall = Eigen::Vector2d::Zero();
};

// Plan-view distance from sentry_v2's footprint to the field's walls; 0 when they overlap.
class ClearanceMap
{
public:
  explicit ClearanceMap(const std::string & share);  // sim's installed share directory
  // root: the chassis pose in the world, tilt included.
  Clearance clearance(const Eigen::Matrix4d & root) const;

  // Also use what sentry_localization's planning_map.yaml adds and sim's field lacks: its
  // bucket as a wall, and the zones `team` must stay out of. Throws unless it has both.
  void add_planning_map(const std::string & file, const std::string & team);
  // Whether the footprint overlaps one of those zones.
  bool in_zone(const Eigen::Matrix4d & root) const;

private:
  std::vector<Eigen::Vector2d> hull(const Eigen::Matrix4d & root) const;

  std::vector<Eigen::Vector3d> footprint_;
  std::vector<std::array<Eigen::Vector2d, 3>> walls_, zones_;
};
}  // namespace sim::field

#endif  // SIM__FIELD_CLEARANCE_HPP_
