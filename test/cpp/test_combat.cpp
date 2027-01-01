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

#include <cmath>
#include <optional>
#include <utility>

#include <Eigen/Core>

#include "sim/combat.hpp"

namespace
{

using Eigen::Matrix4d;
using Eigen::Vector3d;
using sim::combat::Histories;
using sim::combat::Impact;
using sim::combat::Mesh;
using sim::combat::Referee;
using sim::combat::ShotResolver;
using sim::combat::Triangle;

Impact hit(const std::string & victim, int panel, double time, bool eligible = true)
{
  Impact impact;
  impact.victim = victim;
  impact.panel = panel;
  impact.impact_t = time;
  impact.eligible = eligible;
  return impact;
}

ShotResolver resolver_scene()
{
  Mesh hull{{Triangle{{Vector3d(-0.20, -1, -1), Vector3d(-0.20, 1, -1),
          Vector3d(-0.20, 0, 1)}}}};
  Matrix4d panel = Matrix4d::Identity();
  panel(0, 0) = -1.0;
  panel(1, 1) = -1.0;
  panel(0, 3) = -0.25;
  panel(2, 3) = 0.2;
  ShotResolver resolver({}, hull, {panel});
  resolver.ghost_hull = resolver.hull;
  return resolver;
}

Histories moving_root(double speed = 0.0)
{
  return {{"victim", [speed](double seconds) -> std::optional<Matrix4d> {
      Matrix4d root = Matrix4d::Identity();
      root(0, 3) = 2.0 + speed * seconds;
      return root;
    }}};
}

}  // namespace

TEST(Combat, MeshHitIsFiniteAndSelectsNearestObstruction)
{
  const Mesh triangles{
    Triangle{Vector3d(2, -1, -1), Vector3d(2, 1, -1), Vector3d(2, 0, 1)},
    Triangle{Vector3d(1, -1, -1), Vector3d(1, 1, -1), Vector3d(1, 0, 1)}};
  EXPECT_EQ(sim::combat::segment_mesh_hit({0, 0, 0}, {3, 0, 0}, triangles), 1.0 / 3.0);
  EXPECT_FALSE(sim::combat::segment_mesh_hit({0, 0, 0}, {0.5, 0, 0}, triangles));
  EXPECT_FALSE(sim::combat::segment_mesh_hit({0, 2, 0}, {3, 2, 0}, triangles));
}

TEST(Combat, PanelIsAFaceNotAHitSphere)
{
  const Matrix4d panel = Matrix4d::Identity();
  EXPECT_EQ(sim::combat::segment_panel_hit({1, 0, 0}, {-1, 0, 0}, panel), 0.5);
  EXPECT_FALSE(sim::combat::segment_panel_hit({1, 0.08, 0}, {-1, 0.08, 0}, panel));
  EXPECT_FALSE(sim::combat::segment_panel_hit({1, 0, 0.07}, {-1, 0, 0.07}, panel));
}

TEST(Combat, PanelCrossingIsInShooterRightAndFaceUpAxes)
{
  const Matrix4d panel = sim::combat::armor_offset({0, 0, 0}, {0, 0, M_PI});
  const auto crossing =
    sim::combat::segment_panel_crossing({-1, -0.03, -0.02}, {1, -0.03, -0.02}, panel);
  ASSERT_TRUE(crossing);
  EXPECT_TRUE(crossing->from_front);
  EXPECT_NEAR(crossing->point.x(), 0.03, 1e-9);
  EXPECT_NEAR(crossing->point.y(), -0.02, 1e-9);
  EXPECT_FALSE(sim::combat::segment_panel_crossing({1, 0, 0}, {-1, 0, 0}, panel)->from_front);
}

TEST(Combat, DamageDeadTimeIsPerPanelAndHpCannotGoNegative)
{
  Referee referee({{"red", "red"}, {"blue", "blue"}});
  EXPECT_TRUE(referee.apply("blue", .9, hit("red", 0, 1.0)).credited);
  const auto dead_time = referee.apply("blue", 1.0, hit("red", 0, 1.049));
  EXPECT_FALSE(dead_time.credited);
  EXPECT_TRUE(dead_time.valid_enemy_panel_contact);
  EXPECT_TRUE(referee.apply("blue", .9, hit("red", 1, 1.01)).credited);
  EXPECT_EQ(referee.hp("red"), 360);
  for (int tick = 0; tick < 18; ++tick) {
    EXPECT_TRUE(referee.apply("blue", 1.9 + tick * .1, hit("red", 0, 2.0 + tick * .1)).credited);
  }
  EXPECT_EQ(referee.hp("red"), 0);
  EXPECT_EQ(referee.hp("blue"), 400);
  const auto in_flight = referee.apply("blue", 3.6, hit("red", 0, 3.8));
  EXPECT_TRUE(in_flight.defeated_contact);
  EXPECT_FALSE(in_flight.credited);
  EXPECT_FALSE(in_flight.valid_enemy_panel_contact);
  EXPECT_FALSE(in_flight.after_all_opponents_defeated);
  EXPECT_TRUE(referee.apply("blue", 3.8, hit("red", 0, 3.9)).after_all_opponents_defeated);
}

TEST(Combat, FriendlyContactDoesNotDamageArmorOrStartDeadTime)
{
  Referee referee({{"red", "red"}, {"blue", "blue"}, {"ally", "red"}});
  const auto friendly = referee.apply("ally", .9, hit("red", 0, 1.0));
  EXPECT_TRUE(friendly.friendly_contact);
  EXPECT_FALSE(friendly.credited);
  EXPECT_FALSE(friendly.valid_enemy_panel_contact);
  EXPECT_EQ(referee.hp("red"), 400);

  const auto enemy = referee.apply("blue", .91, hit("red", 0, 1.01));
  EXPECT_FALSE(enemy.friendly_contact);
  EXPECT_TRUE(enemy.credited);
  EXPECT_TRUE(enemy.valid_enemy_panel_contact);
  EXPECT_EQ(referee.hp("red"), 380);
}

TEST(Combat, IneligiblePhysicalImpactDoesNotDamageArmor)
{
  Referee referee({{"robot", "red"}, {"shooter", "blue"}});
  EXPECT_FALSE(referee.apply("shooter", .9, hit("robot", 0, 1.0, false)).credited);
  EXPECT_EQ(referee.hp("robot"), 400);
}

TEST(Combat, BallisticPanelHitPrecedesHullAndWallAbsorbsIt)
{
  ShotResolver resolver = resolver_scene();
  const Histories histories = moving_root();
  const Impact impact = resolver.resolve(
    "shooter", {0, 0, 0.2}, {1, 0, 0}, 0.0, histories);
  EXPECT_EQ(impact.impact, "panel");
  EXPECT_TRUE(impact.eligible);
  EXPECT_GT(impact.normal_speed, 12.0);
  resolver.field = {{Triangle{{Vector3d(1, -1, -1), Vector3d(1, 1, -1),
          Vector3d(1, 0, 1)}}}};
  const Impact blocked = resolver.resolve(
    "shooter", {0, 0, 0.2}, {1, 0, 0}, 0.0, histories);
  EXPECT_EQ(blocked.impact, "field");
  EXPECT_LT(blocked.impact_t, impact.impact_t);
}

TEST(Combat, LowRelativeNormalSpeedAndBackFacesCannotDamage)
{
  ShotResolver resolver = resolver_scene();
  const Vector3d origin(0, 0, 0.2);
  const Impact slow = resolver.resolve(
    "shooter", origin, {1, 0, 0}, 0.0, moving_root(16.0));
  EXPECT_FALSE(slow.eligible);
  resolver.armors[0].topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity();
  const Impact back = resolver.resolve(
    "shooter", origin, {1, 0, 0}, 0.0, moving_root());
  EXPECT_EQ(back.impact, "panel");
  EXPECT_FALSE(back.eligible);
}

TEST(Combat, SharedLateralVelocityPreservesTheBallisticHit) {
  ShotResolver resolver = resolver_scene();
  const auto stationary = resolver.resolve(
      "shooter", {0, 0, .2}, {1, 0, 0}, 0, moving_root());
  const Histories translated{{"victim", [](double t) -> std::optional<Matrix4d> {
    auto root = *moving_root().front().second(t);
    root(1, 3) += 2 * t;
    return root;
  }}};
  const auto inherited = resolver.resolve(
      "shooter", {0, 0, .2}, {1, 0, 0}, 0, translated, std::nullopt, 0, {0, 2, 0});
  const auto omitted = resolver.resolve(
      "shooter", {0, 0, .2}, {1, 0, 0}, 0, translated);
  EXPECT_EQ(stationary.impact, "panel");
  EXPECT_EQ(inherited.impact, "panel");
  EXPECT_NEAR(inherited.impact_t, stationary.impact_t, 1e-9);
  EXPECT_NE(omitted.impact, "panel");
}
