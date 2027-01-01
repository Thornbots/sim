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

#include "sim/combat.hpp"
#include "sim/field.hpp"
#include "sim/field_clearance.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>

namespace
{
double gap(double x, double y, double pitch = 0.0)
{
  static const sim::field::ClearanceMap walls(SIM_SOURCE_DIR);
  return walls.clearance(sim::combat::pose_matrix({x, y, 0.03},
           Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX())))).distance;
}

TEST(FieldClearance, MeasuresFromTheArmorRingToTheCentralWall)
{
  EXPECT_NEAR(gap(0.55, 0.0), 0.167, 0.003);
  EXPECT_LT(gap(0.39, 0.0), sim::field::kContactMargin);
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

Eigen::Matrix4d at(double x, double y)
{
  return sim::combat::pose_matrix({x, y, 0.03}, Eigen::Quaterniond::Identity());
}

sim::field::ClearanceMap with_planning_map(const std::string & team, const std::string & added)
{
  const auto file = testing::TempDir() + "planning_map.yaml";
  std::ofstream(file) << "added:\n" << added;
  sim::field::ClearanceMap out(SIM_SOURCE_DIR);
  out.add_planning_map(file, team);
  return out;
}
const char kBucket[] = "  - {blocks: both, disc: [0.0, -3.0, 0.10]}\n";
const char kZones[] =
  "  - {blocks: both, rectangle: [-5.2, 2.7484, -4.7984, 3.15]}\n"
  "  - {blocks: red, rectangle: [4.5, -4.0, 6.0, -2.0]}\n";

TEST(FieldClearance, TheBucketIsAWallOnlyWithThePlanningMap)
{
  const auto added = with_planning_map("red", std::string(kBucket) + kZones);
  const sim::field::ClearanceMap plain(SIM_SOURCE_DIR);
  EXPECT_EQ(added.clearance(at(0.0, -3.0)).distance, 0.0);
  EXPECT_GT(plain.clearance(at(0.0, -3.0)).distance, 0.1);
  EXPECT_NEAR(added.clearance(at(0.0, -2.4)).distance, 0.20, 0.05);
}

TEST(FieldClearance, ZonesDependOnTheTeamAndAreNoWalls)
{
  const auto red = with_planning_map("red", std::string(kBucket) + kZones);
  const auto blue = with_planning_map("blue", std::string(kBucket) + kZones);
  const sim::field::ClearanceMap plain(SIM_SOURCE_DIR);
  EXPECT_TRUE(red.in_zone(at(-5.0, 2.95)));
  EXPECT_TRUE(blue.in_zone(at(-5.0, 2.95)));
  EXPECT_TRUE(red.in_zone(at(5.25, -3.0)));
  EXPECT_FALSE(blue.in_zone(at(5.25, -3.0)));
  EXPECT_FALSE(red.in_zone(at(1.0, 0.0)));
  EXPECT_FALSE(plain.in_zone(at(-5.0, 2.95)));
  EXPECT_EQ(
    red.clearance(at(5.25, -3.0)).distance, plain.clearance(at(5.25, -3.0)).distance);
}

TEST(FieldClearance, APlanningMapWithoutABucketOrZonesIsRefused)
{
  EXPECT_THROW(with_planning_map("red", kBucket), std::runtime_error);
  EXPECT_THROW(with_planning_map("red", kZones), std::runtime_error);
}

TEST(FieldClearance, TiltWidensTheFootprint)
{
  EXPECT_NE(gap(0.7, 0.0, 0.4), gap(0.7, 0.0));
}
}  // namespace
