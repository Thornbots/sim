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

struct SentGoal
{
  double wall_s;
  Eigen::Vector2d goal, robot;
};

inline int plan_breaks(
  const std::vector<Plan> & plans, const std::vector<SentGoal> & goals, double reach)
{
  using Corner = std::pair<size_t, size_t>;
  const auto is = [&](const Corner & c, const Eigen::Vector2d & goal) {
      return (plans[c.first].corners[c.second] - goal).cwiseAbs().maxCoeff() < 0.006;
    };
  std::set<Corner> now;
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
    for (size_t plan = next.begin()->first + 1; plan < plans.size(); ++plan) {
      if (n + 1 < goals.size() && plans[plan].wall_s > goals[n + 1].wall_s) {break;}
      if (!plans[plan].corners.empty() && is({plan, 0}, goal)) {next.insert({plan, 0});}
    }
    now = next;
  }
  return breaks;
}
}
