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

#include <algorithm>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "sim/combat.hpp"
#include "sim/match_scenario.hpp"
#include "sim/referee_hud.hpp"

namespace
{

using sim::referee_hud::Mask;
using sim::referee_hud::Shape;
using sim::referee_hud::Vector3;

const Vector3 kRobot(0.5, -2.0, 0.0);
// Looking at the HUD anchor along the follow camera's heading from 8 m.
const sim::referee_hud::View kView = [] {
    const auto axes = sim::referee_hud::fixed_view(2.35, 0.72, Vector3::Zero());
    const Vector3 back = axes.up.cross(axes.right);  // toward the eye
    return sim::referee_hud::fixed_view(2.35, 0.72, kRobot + Vector3(0, 0, 0.85) + 8.0 * back);
  }();

Mask mask(const std::vector<std::string> & rows)
{
  Mask result{static_cast<int>(rows.front().size()), static_cast<int>(rows.size()), {}};
  for (const auto & row : rows) {
    for (char c : row) {result.lit.push_back(c == '#');}
  }
  return result;
}

const Mask kIcon = mask({"..#..", ".###.", "#####", ".#.#."});

const Shape * part(const std::vector<Shape> & shapes, const std::string & name)
{
  const auto found = std::find_if(shapes.begin(), shapes.end(),
      [&](const Shape & s) {return s.part == name;});
  return found == shapes.end() ? nullptr : &*found;
}

// Extent of a shape along an axis, metres.
std::pair<double, double> span(const Shape & shape, const Vector3 & axis)
{
  double lo = std::numeric_limits<double>::infinity(), hi = -lo;
  for (const auto & p : shape.triangles) {
    lo = std::min(lo, p.dot(axis));
    hi = std::max(hi, p.dot(axis));
  }
  return {lo, hi};
}

// Total area of a shape's triangles, m^2.
double area(const Shape & shape)
{
  double sum = 0;
  for (size_t i = 0; i + 2 < shape.triangles.size(); i += 3) {
    const auto & t = shape.triangles;
    sum += 0.5 * (t[i + 1] - t[i]).cross(t[i + 2] - t[i]).norm();
  }
  return sum;
}

std::vector<Shape> hud(const std::string & team, int hp,
  const sim::referee_hud::View & view = kView)
{
  return sim::referee_hud::layout({team, hp, sim::combat::Referee::kStartHp, kRobot}, kIcon, view);
}

}  // namespace

TEST(RefereeHud, RectanglesTileExactlyTheLitCells)
{
  for (const auto & m : {kIcon, mask({"##.##", "#####", "##.##"}), sim::referee_hud::digit('8')}) {
    std::vector<int> cover(m.lit.size(), 0);
    for (const auto & r : sim::referee_hud::rectangles(m)) {
      for (int y = r[1]; y < r[3]; ++y) {
        for (int x = r[0]; x < r[2]; ++x) {++cover[static_cast<size_t>(y * m.width + x)];}
      }
    }
    for (size_t i = 0; i < cover.size(); ++i) {EXPECT_EQ(cover[i], m.lit[i] ? 1 : 0) << i;}
  }
  // A solid block is one rectangle, not one per pixel.
  EXPECT_EQ(sim::referee_hud::rectangles(mask({"###", "###"})).size(), 1u);
}

TEST(RefereeHud, BarFillTracksRefereeHp)
{
  const auto full = hud("red", 400), hurt = hud("red", 300);
  const auto empty = span(*part(full, "bar_empty"), kView.right);
  const auto fill_full = span(*part(full, "bar_fill"), kView.right);
  const auto fill_hurt = span(*part(hurt, "bar_fill"), kView.right);
  EXPECT_NEAR(fill_full.second - fill_full.first, empty.second - empty.first, 1e-9);
  EXPECT_NEAR((fill_hurt.second - fill_hurt.first) / (empty.second - empty.first), 0.75, 1e-9);
  EXPECT_NEAR(fill_hurt.first, empty.first, 1e-9);  // drains from the right
}

TEST(RefereeHud, HpDigitsAreSolidBlocks)
{
  const auto * hp = part(hud("blue", 380), "hp");
  ASSERT_NE(hp, nullptr);
  int cells = 0;
  for (char c : std::string("380")) {
    const auto & d = sim::referee_hud::digit(c);
    cells += static_cast<int>(std::count(d.lit.begin(), d.lit.end(), true));
  }
  const double cell = 0.011 * 8.0 / 6.0;
  EXPECT_NEAR(area(*hp), cells * cell * cell, 1e-9);  // no gaps between cells
  EXPECT_THROW(sim::referee_hud::digit('x'), std::invalid_argument);
}

TEST(RefereeHud, DefeatedRobotHasNoFillAndADimTeamBadge)
{
  const auto shapes = hud("blue", 0);
  EXPECT_EQ(part(shapes, "bar_fill"), nullptr);
  const auto * badge = part(shapes, "badge");
  ASSERT_NE(badge, nullptr);
  const auto team = sim::referee_hud::team_colour("blue");
  for (size_t channel = 0; channel < 3; ++channel) {
    EXPECT_FLOAT_EQ(badge->rgba[channel], 0.4F * team[channel]);
  }
}

TEST(RefereeHud, TeamColourIsOnlyOnBadgeAndFill)
{
  const auto shapes = hud("blue", 200);
  const auto blue = sim::referee_hud::team_colour("blue");
  for (const auto & shape : shapes) {
    const bool team = shape.part == "badge" || shape.part == "bar_fill";
    EXPECT_EQ(shape.rgba == blue, team) << shape.part;
  }
  EXPECT_THROW(sim::referee_hud::team_colour("green"), std::invalid_argument);
}

TEST(RefereeHud, IconSitsInsideTheBadge)
{
  const auto shapes = hud("red", 400);
  const auto * icon = part(shapes, "icon");
  const auto * badge = part(shapes, "badge");
  ASSERT_NE(icon, nullptr);
  for (const auto & axis : {kView.right, kView.up}) {
    const auto inner = span(*icon, axis), outer = span(*badge, axis);
    EXPECT_GT(inner.first, outer.first);
    EXPECT_LT(inner.second, outer.second);
  }
  EXPECT_EQ(part(sim::referee_hud::layout({"red", 400, 400, kRobot}, Mask{}, kView), "icon"),
    nullptr);
}

TEST(RefereeHud, FacesTheCameraAtConstantScreenSize)
{
  const Vector3 anchor = kRobot + Vector3(0, 0, 0.85);
  const auto near = hud("red", 400,
      sim::referee_hud::fixed_view(2.35, 0.72, anchor + 4.0 * Vector3(1, -1, 1)));
  const auto far = hud("red", 400,
      sim::referee_hud::fixed_view(2.35, 0.72, anchor + 8.0 * Vector3(1, -1, 1)));
  const Vector3 forward = kView.right.cross(kView.up);
  for (const auto & p : part(near, "plate")->triangles) {
    // Every plate corner lies in the plane through the anchor facing the camera.
    EXPECT_NEAR((p - anchor).dot(forward), 0.0, 1e-9);
  }
  const auto width = [&](const std::vector<Shape> & shapes) {
      const auto s = span(*part(shapes, "plate"), kView.right);
      return s.second - s.first;
    };
  EXPECT_NEAR(width(far) / width(near), 2.0, 1e-9);  // twice as far, twice as big
}

TEST(RefereeHud, LightIndicatorSegmentsRoundUpAndDarkenOnlyAtZero)
{
  using sim::referee_hud::lit_segments;
  EXPECT_EQ(lit_segments(400, 400, 10), 10);
  EXPECT_EQ(lit_segments(380, 400, 10), 10);
  EXPECT_EQ(lit_segments(360, 400, 10), 9);
  EXPECT_EQ(lit_segments(20, 400, 10), 1);
  EXPECT_EQ(lit_segments(0, 400, 10), 0);
  EXPECT_EQ(lit_segments(-20, 400, 10), 0);
}

TEST(RefereeHud, EachTeamFieldsASentryAndAStandard)
{
  std::map<std::string, std::vector<std::string>> by_team;
  for (const auto & [name, team] : sim::match_scenario::teams()) {
    by_team[team].push_back(sim::match_scenario::roles().at(name));
  }
  for (auto & [team, roles] : by_team) {
    std::sort(roles.begin(), roles.end());
    EXPECT_EQ(roles, (std::vector<std::string>{"sentry", "standard"})) << team;
  }
  EXPECT_EQ(sim::match_scenario::roles().at("sentry"), "sentry");
  EXPECT_EQ(sim::referee_hud::fallback_number("sentry"), '7');
  EXPECT_EQ(sim::referee_hud::fallback_number("standard"), '3');
}

TEST(RefereeHud, FallbackViewSeparatesLayersAndScalesByDistance)
{
  const sim::referee_hud::Settings settings;
  const Vector3 anchor = kRobot + Vector3(0, 0, settings.height);
  const auto view = sim::referee_hud::fallback_view(2.35, 0.72, anchor,
      settings.fallback_distance);
  EXPECT_NEAR((view.eye - anchor).norm(), settings.fallback_distance, 1e-9);
  const Vector3 toward = (view.eye - anchor).normalized();
  const auto shapes = hud("red", 400, view);
  const double expected_scale = settings.fallback_distance / settings.ref_distance;
  const auto empty = span(*part(shapes, "bar_empty"), view.right);
  EXPECT_NEAR(empty.second - empty.first, sim::referee_hud::kBarLength * expected_scale, 1e-9);
  const auto layer_z = [&](const std::string & name) {
      const auto s = span(*part(shapes, name), toward);
      EXPECT_NEAR(s.first, s.second, 1e-9) << name;
      return s.first - anchor.dot(toward);
    };
  EXPECT_NEAR(layer_z("plate"), 0.0, 1e-9);
  EXPECT_NEAR(layer_z("badge"), 0.004 * expected_scale, 1e-9);
  EXPECT_NEAR(layer_z("bar_empty"), 0.004 * expected_scale, 1e-9);
  EXPECT_NEAR(layer_z("icon"), 0.008 * expected_scale, 1e-9);
  EXPECT_NEAR(layer_z("bar_fill"), 0.008 * expected_scale, 1e-9);
}
