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

#include "sim/planned_goals.hpp"

#include <gtest/gtest.h>

#include <sstream>

namespace
{
// Two corners out and back, then a direct plan; the text around them is waypoint_nav's.
const char * kLog =
  "[waypoint_nav-9] [INFO] [1.0] [waypoint_nav]: Planned in 3 ms, outbound:"
  " (5.25, -0.55) (2.40, -0.55) (0.00, -2.40)\n"
  "[waypoint_nav-9] [INFO] [1.1] [waypoint_nav]: Driving the Nav2 route\n"
  "[waypoint_nav-9] [INFO] [2.0] [waypoint_nav]: Planned in 2 ms, returning:"
  " (2.40, -0.55) (5.25, -3.00)\n"
  "[waypoint_nav-9] [INFO] [3.0] [waypoint_nav]: Planned in 2 ms, outbound: (0.00, -2.40)\n";
const Eigen::Vector2d A(5.25, -.55), B(2.4, -.55), C(0, -2.4), Home(5.25, -3);

int breaks(const std::vector<sim::SentGoal> & goals)
{
  std::istringstream log(kLog);
  return sim::plan_breaks(sim::read_plans(log), goals, .55);
}
}  // namespace

TEST(PlannedGoals, ReadsEveryPlansTimeAndCorners)
{
  std::istringstream log(kLog);
  const auto plans = sim::read_plans(log);
  ASSERT_EQ(plans.size(), 3u);
  EXPECT_EQ(plans[0].corners, (std::vector<Eigen::Vector2d>{A, B, C}));
  EXPECT_EQ(plans[1].corners, (std::vector<Eigen::Vector2d>{B, Home}));
  EXPECT_DOUBLE_EQ(plans[1].wall_s, 2.0);
}

TEST(PlannedGoals, AcceptsPlansDrivenInOrder)
{
  EXPECT_EQ(
    breaks({{1.1, A, Home}, {1.2, B, A}, {1.3, C, B}, {2.1, B, C}, {2.2, Home, B},
      {3.1, C, Home}}), 0);
  // A retreat to the corner already sent, on a plan that starts there.
  EXPECT_EQ(breaks({{1.1, A + Eigen::Vector2d(.004, 0), Home}, {1.2, B, A}, {2.2, Home, B}}), 0);
}

TEST(PlannedGoals, AcceptsACornerTheRobotAlreadyStandsAt)
{
  EXPECT_EQ(breaks({{1.1, B, A}, {1.3, C, B}, {2.1, Home, B}}), 0);
}

TEST(PlannedGoals, CountsASkippedCorner)
{
  EXPECT_EQ(breaks({{1.1, A, Home}, {1.2, C, A}}), 1);
  EXPECT_EQ(breaks({{1.1, A, Home}, {1.2, B, Home}, {1.3, C, B}}), 1) << "never reached A";
}

TEST(PlannedGoals, CountsAGoalOnNoPlanAnOldOneOrOneNotMadeYet)
{
  EXPECT_EQ(breaks({{1.1, A, Home}, {1.2, {3, 1}, A}, {1.3, B, A}}), 1);
  EXPECT_EQ(breaks({{1.1, A, Home}, {2.1, B, C}, {2.2, Home, B}, {2.3, A, Home}}), 1);
  EXPECT_EQ(breaks({{1.1, A, Home}, {1.2, Home, A}}), 1);
}

TEST(PlannedGoals, CountsEveryGoalWhenNothingWasPlanned)
{
  EXPECT_EQ(sim::plan_breaks({}, {{1, A, Home}, {2, B, A}}, .55), 2);
}
