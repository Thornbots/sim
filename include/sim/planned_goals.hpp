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
#pragma once

#include <Eigen/Core>

#include <istream>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace sim
{
struct Plan
{
  double wall_s;
  std::vector<Eigen::Vector2d> corners;
};

// Each plan waypoint_nav logs as "[wall_s] [waypoint_nav]: Planned in N ms, outbound: (x, y)".
inline std::vector<Plan> read_plans(std::istream & log)
{
  std::vector<Plan> plans;
  for (std::string line; std::getline(log, line); ) {
    auto at = line.find("] [waypoint_nav]: Planned in ");
    if (at == std::string::npos) {continue;}
    plans.push_back({std::stod(line.substr(line.rfind('[', at) + 1)), {}});
    while ((at = line.find('(', at)) != std::string::npos) {
      const auto comma = line.find(',', at);
      plans.back().corners.push_back(
        {std::stod(line.substr(at + 1)), std::stod(line.substr(comma + 1))});
      at = comma;
    }
  }
  return plans;
}

// A new NAV_GOAL, when it came and where the robot was.
struct SentGoal
{
  double wall_s;
  Eigen::Vector2d goal, robot;
};

// Goals that were not the next corner of the current plan or the start of a newer one already
// logged. A corner counts as passed only if the robot was within `reach` of it. The first goal
// may be any corner. Plans are logged to the centimetre.
inline int plan_breaks(
  const std::vector<Plan> & plans, const std::vector<SentGoal> & goals, double reach)
{
  using Corner = std::pair<size_t, size_t>;  // plan, corner
  const auto is = [&](const Corner & c, const Eigen::Vector2d & goal) {
      return (plans[c.first].corners[c.second] - goal).cwiseAbs().maxCoeff() < 0.006;
    };
  std::set<Corner> now;  // every corner the last goal may have been
  int breaks = 0;
  for (size_t n = 0; n < goals.size(); ++n) {
    const auto & [wall_s, goal, robot] = goals[n];
    std::set<Corner> next, anywhere;
    const auto passed = [&, robot = robot](size_t plan, size_t corner) {
        return (plans[plan].corners[corner] - robot).norm() <= reach;
      };
    const auto follow = [&, goal = goal](size_t plan, size_t corner) {
        for (; corner < plans[plan].corners.size(); ++corner) {
          if (is({plan, corner}, goal)) {next.insert({plan, corner});}
          if (!passed(plan, corner)) {break;}
        }
      };
    for (const auto & [plan, corner] : now) {
      if (passed(plan, corner)) {follow(plan, corner + 1);}
    }
    for (size_t plan = 0; plan < plans.size() && plans[plan].wall_s <= wall_s; ++plan) {
      if (!now.empty() && plan > now.begin()->first) {follow(plan, 0);}
      for (size_t i = 0; i < plans[plan].corners.size(); ++i) {
        if (is({plan, i}, goal)) {anywhere.insert({plan, i});}
      }
    }
    if (next.empty()) {
      breaks += n > 0 || anywhere.empty();
      next = anywhere;
    }
    if (next.empty()) {continue;}
    // Until the next goal, a newer plan may start with this one.
    for (size_t plan = next.begin()->first + 1; plan < plans.size(); ++plan) {
      if (n + 1 < goals.size() && plans[plan].wall_s > goals[n + 1].wall_s) {break;}
      if (!plans[plan].corners.empty() && is({plan, 0}, goal)) {next.insert({plan, 0});}
    }
    now = next;
  }
  return breaks;
}
}  // namespace sim
