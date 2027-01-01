// Copyright 2026 Thornbots
// Licensed under the GNU General Public License, version 3 or later.

#ifndef SIM__CV_HEAD_AIM_CORE_HPP_
#define SIM__CV_HEAD_AIM_CORE_HPP_

#include <utility>

#include <Eigen/Core>

namespace sim::cv_head_aim
{

constexpr double kHeadlinkOriginX = 0.000000000;
constexpr double kHeadlinkOriginY = 0.000000000;
constexpr double kHeadlinkOriginZ = 0.267503694;
constexpr double kHeadpitchOriginX = 0.000000000;
constexpr double kHeadpitchOriginY = 0.000000000;
constexpr double kHeadpitchOriginZ = 0.136000000;
constexpr double kMuzzlelinkOriginX = 0.172976400;
constexpr double kMuzzlelinkOriginY = 0.001902690;
constexpr double kMuzzlelinkOriginZ = 0.000000000;
constexpr double kBoreY = kHeadpitchOriginY + kMuzzlelinkOriginY;
constexpr double kPivotZ = kHeadlinkOriginZ + kHeadpitchOriginZ;
// The solver works from the pitch axis, so the bore must cross it.
static_assert(kHeadpitchOriginX == 0.0 && kMuzzlelinkOriginZ == 0.0);
// rad, positive down: the firmware's MAX_PITCH_DOWN (5 deg) and MAX_PITCH_UP (20 deg) for the
// sentry, whose names are the other way round.
constexpr double kPitchLower = -0.087266463;
constexpr double kPitchUpper = 0.349065850;

double wrap_to_pi(double angle);
std::pair<double, double> solve_head_angles(const Eigen::Vector3d & target_root);

}

#endif
