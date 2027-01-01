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

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>

#include <Eigen/Geometry>

#include "sim/cv_head_aim_core.hpp"

namespace
{

using Eigen::Vector3d;

std::pair<Vector3d, Vector3d> muzzle_pose(double theta_y, double theta_p)
{
  const Vector3d p_head(0, 0, 0.267503694);
  const Eigen::Matrix3d r_head = Eigen::AngleAxisd(theta_y, Vector3d::UnitZ()).toRotationMatrix();
  const Vector3d p_pitch = p_head + r_head * Vector3d(0, 0, 0.136);
  const Eigen::Matrix3d r_pitch = r_head *
    Eigen::AngleAxisd(theta_p, Vector3d::UnitY()).toRotationMatrix();
  const Vector3d p_muzzle = p_pitch + r_pitch * Vector3d(0.1729764, 0.00190269, 0);
  return {p_muzzle, r_pitch * Vector3d::UnitX()};
}

}  // namespace

TEST(CvHeadAim, MuzzleConstantsMatchIndependentFk)
{
  for (double theta_y : {0.0, 0.7, -2.5}) {
    for (double theta_p : {0.0, 0.5}) {
      const auto [pos, direction] = muzzle_pose(theta_y, theta_p);
      (void)direction;
      EXPECT_NEAR(
        pos.z(),
        sim::cv_head_aim::kPivotZ - sim::cv_head_aim::kMuzzlelinkOriginX * std::sin(theta_p), 1e-12);
    }
  }
  const auto [pos, direction] = muzzle_pose(0.0, 0.0);
  (void)direction;
  EXPECT_NEAR(pos.x(), sim::cv_head_aim::kMuzzlelinkOriginX, 1e-12);
  EXPECT_NEAR(pos.y(), sim::cv_head_aim::kBoreY, 1e-12);
}

TEST(CvHeadAim, RandomAnglesRoundTrip)
{
  std::mt19937 rng(0);
  std::uniform_real_distribution<double> yaw(-3.0, 3.0);
  std::uniform_real_distribution<double> pitch(-0.6, 0.6);
  std::uniform_real_distribution<double> range(0.5, 12.0);
  for (int i = 0; i < 200; ++i) {
    const double theta_y = yaw(rng);
    const double theta_p = pitch(rng);
    const auto [pos, forward] = muzzle_pose(theta_y, theta_p);
    const Vector3d target = pos + range(rng) * forward;
    const auto [est_y, est_p] = sim::cv_head_aim::solve_head_angles(target);
    EXPECT_LT(std::abs(sim::cv_head_aim::wrap_to_pi(est_y - theta_y)), 1e-9);
    EXPECT_NEAR(est_p, theta_p, 1e-9);
  }
}

TEST(CvHeadAim, SolvedRayPassesThroughTargetPoint)
{
  const std::array<Vector3d, 6> targets{{
    {3.0, 0.0, 0.3}, {2.7, 0.0, 0.3}, {1.0, -1.0, 0.0},
    {-4.0, 2.0, 1.2}, {0.5, 0.0, 0.3}, {0.0, -3.0, 0.1}}};
  for (const auto & target : targets) {
    const auto [theta_y, theta_p] = sim::cv_head_aim::solve_head_angles(target);
    const auto [pos, forward] = muzzle_pose(theta_y, theta_p);
    const Vector3d relative = target - pos;
    const double along = relative.dot(forward);
    EXPECT_GT(along, 0.0);
    EXPECT_LT((relative - along * forward).norm(), 1e-9);
  }
}

TEST(CvHeadAim, TargetLevelWithRootIsAimedDownward)
{
  const auto [yaw, pitch] = sim::cv_head_aim::solve_head_angles(Vector3d(5.0, 0.0, 0.0));
  (void)yaw;
  EXPECT_GT(pitch, 0.0);
  EXPECT_NEAR(pitch, std::atan2(sim::cv_head_aim::kPivotZ, 5.0), 2e-3);
}

TEST(CvHeadAim, LateralMuzzleOffsetShiftsAzimuth)
{
  const auto [yaw, pitch] = sim::cv_head_aim::solve_head_angles(Vector3d(5.0, 0.0, 0.0));
  (void)pitch;
  EXPECT_GT(std::abs(yaw), 1e-4);
  EXPECT_NEAR(yaw, -std::asin(sim::cv_head_aim::kBoreY / 5.0), 1e-4);
}
