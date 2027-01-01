// Copyright 2026 Thornbots
// Licensed under the GNU General Public License, version 3 or later.

#include "sim/cv_head_aim_core.hpp"

#include <cmath>

namespace sim::cv_head_aim
{

double wrap_to_pi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

std::pair<double, double> solve_head_angles(const Eigen::Vector3d & target_root)
{
  const double x = target_root.x() - kHeadlinkOriginX;
  const double y = target_root.y() - kHeadlinkOriginY;
  const double horiz = std::hypot(x, y);
  const double bearing = horiz > 0.0 ? std::atan2(y, x) : 0.0;
  const double ratio = horiz > std::abs(kBoreY) ?
    kBoreY / horiz : std::copysign(1.0, kBoreY);
  const double phi = bearing - std::asin(ratio);

  const double r = x * std::cos(phi) + y * std::sin(phi);
  const double dz = target_root.z() - kPivotZ;
  const double pitch = r != 0.0 || dz != 0.0 ? std::atan2(-dz, r) : 0.0;
  return {phi, pitch};
}

}
