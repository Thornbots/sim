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

#include "sim/combat_visuals.hpp"

namespace
{
namespace visuals = sim::combat_visuals;

TEST(CombatVisuals, SamplesTheBallFromMuzzleUntilImpact)
{
  const Eigen::Vector3d muzzle(1.0, 2.0, 0.5);
  const auto trajectory = sim::combat::launch_trajectory(
    muzzle, Eigen::Vector3d::UnitX(), Eigen::Vector3d(-1.0, 2.0, 0.5));
  const visuals::Flight flight{trajectory, 2.0, 2.2};

  EXPECT_FALSE(flight.position(1.999));
  ASSERT_TRUE(flight.position(2.0));
  EXPECT_TRUE(flight.position(2.0)->isApprox(muzzle));
  ASSERT_TRUE(flight.position(2.1));
  const Eigen::Vector3d expected(3.1, 2.2, 0.55 + 0.005 * sim::combat::kGravity);
  EXPECT_TRUE(flight.position(2.1)->isApprox(expected));
  EXPECT_FALSE(flight.position(2.2));
}

TEST(CombatVisuals, BallIsASingleFluorescentSphereAtEveryDistance)
{
  const Eigen::Vector3d position(1.0, -2.0, 0.5);
  const auto near = visuals::ball_marker(7, position, position + Eigen::Vector3d::UnitX());
  const auto far = visuals::ball_marker(7, position, position + 10 * Eigen::Vector3d::UnitX());
  EXPECT_EQ(near.type(), gz::msgs::Marker::SPHERE);
  EXPECT_EQ(near.visibility(), gz::msgs::Marker::GUI);
  EXPECT_EQ(near.id(), far.id());
  EXPECT_EQ(far.point_size(), 0);
  EXPECT_DOUBLE_EQ(far.pose().position().x(), position.x());
  EXPECT_DOUBLE_EQ(far.pose().position().y(), position.y());
  EXPECT_DOUBLE_EQ(far.pose().position().z(), position.z());
  EXPECT_DOUBLE_EQ(near.scale().x(), 0.017);
  EXPECT_DOUBLE_EQ(far.scale().x(), 0.12);
  EXPECT_DOUBLE_EQ(far.scale().x(), far.scale().y());
  EXPECT_DOUBLE_EQ(far.scale().x(), far.scale().z());
  const auto & glow = far.material().emissive();
  EXPECT_GT(glow.g(), glow.r());
  EXPECT_GT(glow.r(), glow.b());
}

TEST(CombatVisuals, RepeatedHitsExtendOnlyTheHitPanelsBlink)
{
  visuals::PanelLight hit_panel, other_panel;
  hit_panel.hit(2.0);
  EXPECT_FALSE(hit_panel.dark(1.999, false));
  EXPECT_TRUE(hit_panel.dark(2.0, false));
  EXPECT_FALSE(other_panel.dark(2.0, false));
  EXPECT_TRUE(hit_panel.dark(2.149, false));
  EXPECT_FALSE(hit_panel.dark(2.150, false));
  hit_panel.hit(2.1);
  EXPECT_TRUE(hit_panel.dark(2.2, false));
  EXPECT_FALSE(hit_panel.dark(2.250, false));
  EXPECT_TRUE(hit_panel.dark(3.0, true));
  EXPECT_TRUE(other_panel.dark(3.0, true));
}
}  // namespace
