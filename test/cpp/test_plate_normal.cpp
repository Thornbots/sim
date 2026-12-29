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

// The bench's normals against roi_depth_node's documented behaviour on the same plate.
// The fractions are from 1500 draws per pose of the node's algorithm (2026-12-29).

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
  double published = 0.0, covered = 0.0, mean_yaw = 0.0;
  std::vector<double> errors;
};

struct Plate
{
  Eigen::Vector3d center, right, up;
};

// A plate `range` ahead, canted 15 deg up, turned `yaw` off facing the camera.
Plate plate_at(double range, double yaw)
{
  const double cant = 15.0 * M_PI / 180.0;
  const Eigen::Vector3d normal(
    -std::cos(cant) * std::cos(yaw), -std::cos(cant) * std::sin(yaw), std::sin(cant));
  const Eigen::Vector3d right = Eigen::Vector3d::UnitZ().cross(normal).normalized();
  return {{range, 0.0, 0.0}, right, normal.cross(right)};
}

Sample sample(double range, double yaw)
{
  constexpr int kDraws = 1500;
  std::mt19937_64 rng(1);
  std::normal_distribution<double> pixel(0.0, 1.0);
  const Plate p = plate_at(range, yaw);
  Sample out;
  for (int i = 0; i < kDraws; ++i) {
    std::array<double, 8> noise;
    for (double & n : noise) {n = pixel(rng);}
    const auto got = sim::measure_plate_normal(p.center, p.right, p.up, noise, 1.0, 0.03);
    if (!got) {continue;}
    EXPECT_NEAR(got->normal.norm(), 1.0, 1e-9);
    EXPECT_LT(got->normal.x(), 0.0) << "the normal faces the camera";
    const double seen = std::atan2(-got->normal.y(), -got->normal.x());
    const double error = std::remainder(seen - yaw, 2.0 * M_PI);
    out.errors.push_back(std::abs(error));
    out.covered += std::abs(error) <= 3.0 * got->yaw_std;
    out.mean_yaw += seen;
  }
  out.published = static_cast<double>(out.errors.size()) / kDraws;
  if (!out.errors.empty()) {
    out.covered /= static_cast<double>(out.errors.size());
    out.mean_yaw /= static_cast<double>(out.errors.size());
  }
  return out;
}
}  // namespace

TEST(PlateNormal, HeadOnPublishesAboutTwoInFiveWithAnHonestStd)
{
  const auto s = sample(3.0, 0.0);
  EXPECT_NEAR(s.published, 0.40, 0.06);
  EXPECT_NEAR(s.mean_yaw, 0.0, 0.02);
  EXPECT_GT(s.covered, 0.99);
}

TEST(PlateNormal, AnUnresolvedFlipWithholdsNearlyEveryNormalAt45Degrees)
{
  for (const double range : {2.0, 3.0, 4.0}) {
    for (const double yaw : {-M_PI / 4.0, M_PI / 4.0}) {
      EXPECT_LT(sample(range, yaw).published, 0.02) << range << " m, yaw " << yaw;
    }
  }
}

TEST(PlateNormal, OffTheColourImageOrBehindIsWithheld)
{
  auto p = plate_at(3.0, 0.0);
  p.center.y() = 2.2;  // 36.3 deg left; the image ends at 34.5
  EXPECT_FALSE(sim::measure_plate_normal(p.center, p.right, p.up, {}, 1.0, 0.03));
  p.center = {-3.0, 0.0, 0.0};
  EXPECT_FALSE(sim::measure_plate_normal(p.center, p.right, p.up, {}, 1.0, 0.03));
}
