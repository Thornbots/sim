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
#include <gtest/gtest.h>
#include <gtest/gtest.h>

#include <cmath>

#include "sim/normal_noise_model.hpp"

namespace
{

// A plate whose normal is turned `theta` rad from the line of sight.
double std_at(double theta, double range, double px = 1.0, double floor = 0.03)
{
  const Eigen::Vector3d to_cam(1.0, 0.0, 0.0);
  const Eigen::Vector3d n(std::cos(theta), std::sin(theta), 0.0);
  return sim::plate_normal_yaw_std(n, to_cam, range, px, floor);
}

}  // namespace

TEST(NormalNoiseModel, HeadOnYawIsUnmeasuredAt3m)
{
  // Only bar-length perspective is left: 2 px / (615*0.055*0.135/9) > pi.
  EXPECT_DOUBLE_EQ(std_at(0.0, 3.0), M_PI);
}

TEST(NormalNoiseModel, ObliquePlateMatchesRoiDepthNodesModel)
{
  // roi_depth_query::normalYawStd at 45 degrees, 3 m, 1 px.
  const double t = M_PI / 4.0, f = 615.0, W = 0.135, H = 0.055, z = 3.0;
  const double persp = f * H * W * std::cos(t) / (z * z), width = f * W * std::sin(t) / z;
  const double expected = 1.0 / std::sqrt(persp * persp / 4.0 + width * width);
  EXPECT_NEAR(std_at(t, z), expected, 1e-12);
  EXPECT_NEAR(std_at(t, z), 0.051, 0.001);
  EXPECT_DOUBLE_EQ(std_at(-t, z), std_at(t, z));
}

TEST(NormalNoiseModel, NoiseGrowsWithRangeAndFloors)
{
  EXPECT_GT(std_at(0.5, 6.0), std_at(0.5, 3.0));
  EXPECT_NEAR(std_at(0.5, 3.0, 2.0), 2.0 * std_at(0.5, 3.0), 1e-12);
  EXPECT_DOUBLE_EQ(std_at(1.2, 0.5, 1.0, 0.03), 0.03);
  EXPECT_DOUBLE_EQ(std_at(0.0, 3.0, 0.0, 0.03), 0.03);
}
