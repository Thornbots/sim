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

#ifndef SIM__COMBAT_VISUALS_HPP_
#define SIM__COMBAT_VISUALS_HPP_

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "gz/msgs/marker.pb.h"
#include "sim/combat.hpp"

namespace sim::combat_visuals
{

inline constexpr double kBlinkSeconds = 0.15;
inline constexpr char kRefereePanelHit[] = "armor_panel_hit";

struct Flight
{
  combat::Trajectory trajectory;
  double launch;
  double end;
  double checked_through;

  std::optional<Eigen::Vector3d> position(double time) const
  {
    if (time < launch || time >= end || checked_through < launch) {return std::nullopt;}
    return trajectory.position(std::min(time, checked_through) - launch);
  }
};

struct PanelLight
{
  double off_from = 0.0;
  double off_until = 0.0;

  void hit(double impact)
  {
    if (impact >= off_until) {off_from = impact;}
    off_until = std::max(off_until, impact + kBlinkSeconds);
  }

  void cancel() {*this = {};}

  bool dark(double time, bool defeated) const
  {
    return defeated || (time >= off_from && time < off_until);
  }
};

struct DisplayClock
{
  bool update(double time);
  std::optional<double> previous;
};

gz::msgs::Marker ball_marker(
  uint64_t id, const Eigen::Vector3d & position, const Eigen::Vector3d & eye);

class Display
{
public:
  Display(
    bool balls, bool armor, std::function<double()> clock,
    std::function<std::chrono::steady_clock::time_point()> wall_clock =
    std::chrono::steady_clock::now);
  ~Display();

  void flight(const std::string & shooter, const Flight & flight);
  void hit(const std::string & robot, int panel);
  void defeat(const std::string & robot);

private:
  class Worker;
  std::unique_ptr<Worker> worker_;
};

}  // namespace sim::combat_visuals

#endif  // SIM__COMBAT_VISUALS_HPP_
