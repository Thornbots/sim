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
#include <gtest/gtest.h>

#include <cmath>

#include "sim/normal_noise_model.hpp"

namespace
{

double std_at(double theta, double range, double px = 1.0, double floor = 0.03)
{
  const Eigen::Vector3d to_cam(1.0, 0.0, 0.0);
  const Eigen::Vector3d n(std::cos(theta), std::sin(theta), 0.0);
  return sim::plate_normal_yaw_std(n, to_cam, range, px, floor, sim::PlateBars{});
}

}  // namespace

TEST(NormalNoiseModel, HeadOnYawIsUnmeasuredAt3m)
{
  EXPECT_DOUBLE_EQ(std_at(0.0, 3.0), M_PI);
}

TEST(NormalNoiseModel, ObliquePlateMatchesRoiDepthNodesModel)
{
  const double t = M_PI / 4.0, f = 615.0, W = sim::kNormalBarSpacingM, H = sim::kNormalBarLengthM, z = 3.0;
  const double persp = f * H * W * std::cos(t) / (z * z), width = f * W * std::sin(t) / z;
  const double expected = 1.0 / std::sqrt(persp * persp / 4.0 + width * width);
  EXPECT_NEAR(std_at(t, z), expected, 1e-12);
  EXPECT_NEAR(std_at(t, z), 0.053, 0.001);
  EXPECT_DOUBLE_EQ(std_at(-t, z), std_at(t, z));
}

TEST(NormalNoiseModel, NoiseGrowsWithRangeAndFloors)
{
  EXPECT_GT(std_at(0.5, 6.0), std_at(0.5, 3.0));
  EXPECT_NEAR(std_at(0.5, 3.0, 2.0), 2.0 * std_at(0.5, 3.0), 1e-12);
  EXPECT_DOUBLE_EQ(std_at(1.2, 0.5, 1.0, 0.03), 0.03);
  EXPECT_DOUBLE_EQ(std_at(0.0, 3.0, 0.0, 0.03), 0.03);
}
