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

#include "sim/combat.hpp"
#include "sim/field.hpp"
#include "sim/field_clearance.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace
{
double gap(double x, double y, double pitch = 0.0)
{
  static const sim::field::ClearanceMap walls(SIM_SOURCE_DIR);
  return walls.clearance(sim::combat::pose_matrix({x, y, 0.03},
           Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX())))).distance;
}

// The Central Wall's face is x = 0.085 m and the wheels reach 0.342 m from the centre.
TEST(FieldClearance, MeasuresFromTheWheelsToTheCentralWall)
{
  EXPECT_NEAR(gap(0.55, 0.0), 0.123, 0.003);
  EXPECT_LT(gap(0.42, 0.0), sim::field::kContactMargin);
  EXPECT_EQ(gap(0.2, 0.0), 0.0);
}

TEST(FieldClearance, DriftLoopCornersClearEveryWall)
{
  for (const double x : {-1.0, 1.0}) {
    for (const double y : {-1.0, 1.0}) {
      EXPECT_GT(gap(sim::field::kLoopCentre[0] + x, sim::field::kLoopCentre[1] + y), 0.1)
        << x << " " << y;
    }
  }
}

TEST(FieldClearance, TiltWidensTheFootprint)
{
  EXPECT_NE(gap(0.7, 0.0, 0.4), gap(0.7, 0.0));
}
}  // namespace
