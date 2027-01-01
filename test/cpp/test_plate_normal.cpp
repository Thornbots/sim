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

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "sim/plate_normal.hpp"

namespace
{
struct Sample
{
  double published = 0.0, covered = 0.0, mean_yaw = 0.0, trusted = 0.0;
  std::vector<double> errors;
};

struct Plate
{
  Eigen::Vector3d center, right, up;
};

Plate plate_at(double range, double yaw)
{
  const double cant = 15.0 * M_PI / 180.0;
  const Eigen::Vector3d normal(
    -std::cos(cant) * std::cos(yaw), -std::cos(cant) * std::sin(yaw), std::sin(cant));
  const Eigen::Vector3d right = Eigen::Vector3d::UnitZ().cross(normal).normalized();
  return {{range, 0.0, 0.0}, right, normal.cross(right)};
}

Sample sample(double range, double yaw, const sim::PlateBars & bars = {})
{
  constexpr int kDraws = 1500;
  std::mt19937_64 rng(1);
  std::normal_distribution<double> pixel(0.0, 1.0);
  const Plate p = plate_at(range, yaw);
  Sample out;
  for (int i = 0; i < kDraws; ++i) {
    std::array<double, 8> noise;
    for (double & n : noise) {n = pixel(rng);}
    const auto got = sim::measure_plate_normal(p.center, p.right, p.up, noise, 1.0, 0.03, bars);
    if (!got) {continue;}
    EXPECT_NEAR(got->normal.norm(), 1.0, 1e-9);
    EXPECT_LT(got->normal.x(), 0.0) << "the normal faces the camera";
    const double seen = std::atan2(-got->normal.y(), -got->normal.x());
    const double error = std::abs(std::remainder(seen - yaw, 2.0 * M_PI));
    const double mirror_error = std::abs(std::remainder(-seen - yaw, 2.0 * M_PI));
    out.errors.push_back(error);
    out.covered += std::min(error, mirror_error) <= 3.0 * got->yaw_std;
    out.trusted += got->yaw_std < 0.3;
    out.mean_yaw += seen;
  }
  out.published = static_cast<double>(out.errors.size()) / kDraws;
  if (!out.errors.empty()) {
    out.covered /= static_cast<double>(out.errors.size());
    out.trusted /= static_cast<double>(out.errors.size());
    out.mean_yaw /= static_cast<double>(out.errors.size());
  }
  return out;
}
}  // namespace

TEST(PlateNormal, HeadOnNormalsArePublishedButNotTrusted)
{
  const auto s = sample(3.0, 0.0);
  EXPECT_GT(s.published, 0.99);
  EXPECT_NEAR(s.mean_yaw, 0.0, 0.02);
  EXPECT_LT(s.trusted, 0.01);
  EXPECT_GT(s.covered, 0.99);
}

TEST(PlateNormal, TurnedNormalsArePublishedAndCoveredUpToTheirMirror)
{
  for (const double range : {2.0, 3.0, 4.0}) {
    for (const double yaw : {-M_PI / 4.0, M_PI / 4.0, 7.0 * M_PI / 18.0}) {
      const auto s = sample(range, yaw);
      EXPECT_GT(s.published, 0.99) << range << " m, yaw " << yaw;
      EXPECT_GT(s.covered, 0.95) << range << " m, yaw " << yaw;
    }
  }
}

TEST(PlateNormal, TheSolverUsesTheGivenPanelSize)
{
  const sim::PlateBars sticker{0.131, 0.055}, led{0.10931, 0.08359};
  const auto p = plate_at(3.0, M_PI / 4.0);
  const auto old_panel = sim::measure_plate_normal(p.center, p.right, p.up, {}, 1.0, 0.0, sticker);
  const auto new_panel = sim::measure_plate_normal(p.center, p.right, p.up, {}, 1.0, 0.0, led);
  ASSERT_TRUE(old_panel && new_panel);
  EXPECT_NEAR(std::atan2(-old_panel->normal.y(), -old_panel->normal.x()), M_PI / 4.0, 1e-6);
  EXPECT_NEAR(std::atan2(-new_panel->normal.y(), -new_panel->normal.x()), M_PI / 4.0, 1e-6);
  EXPECT_GT(std::abs(old_panel->yaw_std - new_panel->yaw_std), 0.01);
  EXPECT_GT(sample(3.0, M_PI / 4.0, sticker).covered, 0.95);
}

TEST(PlateNormal, OffTheColourImageOrBehindIsWithheld)
{
  auto p = plate_at(3.0, 0.0);
  p.center.y() = 2.2;
  EXPECT_FALSE(sim::measure_plate_normal(p.center, p.right, p.up, {}, 1.0, 0.03, {}));
  p.center = {-3.0, 0.0, 0.0};
  EXPECT_FALSE(sim::measure_plate_normal(p.center, p.right, p.up, {}, 1.0, 0.03, {}));
}
