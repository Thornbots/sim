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

#ifndef SIM__COMBAT_HPP_
#define SIM__COMBAT_HPP_

#include <array>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace sim::combat
{

using Triangle = std::array<Eigen::Vector3d, 3>;
using Mesh = std::vector<Triangle>;
using PoseHistory = std::function<std::optional<Eigen::Matrix4d>(double)>;
using Histories = std::vector<std::pair<std::string, PoseHistory>>;

constexpr double kGravity = -9.80665;
constexpr double kMuzzleSpeed = 23.0;  // sentry shot speed, as MCBV3's initialShotVelocity
// Sentry shots leave this far below the barrel line (rad), as MCBV3's
// SHOT_PITCH_DOWN_BIAS (robot fit less the head sag it included).
constexpr double kShotPitchDownBias = 0.024;
// Ghost bodies reuse the sentry collision hull, shrunk horizontally so no hull
// part covers the sentry armor layout: E27 R42 forbids self-obscured armor.
// 0.75 still hid part of armor_0 behind the hull's +x+y corner.
constexpr double kGhostHullScale = 0.65;
constexpr double kStepS = 0.01;
constexpr double kFlightS = 0.5;
constexpr double kPanelWidth = 0.135;
constexpr double kPanelHeight = 0.125;

Eigen::Matrix4d pose_matrix(
  const Eigen::Vector3d & position, const Eigen::Quaterniond & orientation);
Eigen::Matrix4d armor_offset(
  const Eigen::Vector3d & position, const Eigen::Vector3d & rpy);
Mesh transform_mesh(const Mesh & mesh, const Eigen::Matrix4d & transform);
Mesh load_stl(const std::filesystem::path & path);
// Load field collisions in world coordinates from the installed sim share directory.
Mesh load_field(const std::filesystem::path & share);
std::optional<double> segment_mesh_hit(
  const Eigen::Vector3d & start, const Eigen::Vector3d & end, const Mesh & triangles);
std::optional<double> segment_panel_hit(
  const Eigen::Vector3d & start, const Eigen::Vector3d & end, const Eigen::Matrix4d & panel);

// Where a segment crosses a panel's plane, face bounds ignored: the fraction
// along it and the point in panel axes (y to the right of a shooter facing the
// panel, z up its face), and whether it came from the outer side.
struct PanelCrossing
{
  double fraction;
  Eigen::Vector2d point;
  bool from_front;
};
std::optional<PanelCrossing> segment_panel_crossing(
  const Eigen::Vector3d & start, const Eigen::Vector3d & end, const Eigen::Matrix4d & panel);

struct Trajectory
{
  Eigen::Vector3d origin;
  Eigen::Vector3d velocity;

  Eigen::Vector3d position(double elapsed) const;
};
Trajectory launch_trajectory(
  const Eigen::Vector3d & origin, const Eigen::Vector3d & barrel,
  const Eigen::Vector3d & inherited_velocity);

struct Impact
{
  double impact_t = 0.0;
  std::string impact;
  std::optional<std::string> victim;
  std::optional<int> panel;
  bool eligible = false;
  double normal_speed = 0.0;
  // The front-side panel-plane crossing nearest a panel centre up to the
  // impact: where a hit landed on its panel, or how a near miss passed one.
  std::optional<int> crossing_panel;
  std::optional<Eigen::Vector2d> crossing;
  bool pending = false;
  int next_step = 0;
};

class ShotResolver
{
public:
  ShotResolver(Mesh field, Mesh hull, std::vector<Eigen::Matrix4d> armors);

  Impact resolve(
    const std::string & shooter, const Eigen::Vector3d & origin,
    const Eigen::Vector3d & barrel, double launch, const Histories & histories,
    std::optional<double> until = std::nullopt, int start_step = 0,
    const Eigen::Vector3d & launch_velocity = Eigen::Vector3d::Zero()) const;
  // Fills impact.crossing over the flight up to impact.impact_t.
  void add_crossing(
    Impact & impact, const std::string & shooter, const Eigen::Vector3d & origin,
    const Eigen::Vector3d & velocity, double launch, const Histories & histories) const;

  Mesh field;
  Mesh hull;
  Mesh ghost_hull;
  std::vector<Eigen::Matrix4d> armors;
};

struct ShotRuling
{
  bool credited = false;
  bool friendly_contact = false;
  bool defeated_contact = false;
  bool valid_enemy_panel_contact = false;
  bool after_all_opponents_defeated = false;
};

class Referee
{
public:
  static constexpr int kStartHp = 400;  // Sentry maximum HP; see ARCC_2026_SENTRY_CONTEXT.md

  explicit Referee(std::vector<std::pair<std::string, std::string>> teams);

  ShotRuling apply(const std::string & shooter, double launch, const Impact & impact);
  int hp(const std::string & robot) const;
  const std::vector<std::pair<std::string, int>> & hit_points() const {return hp_;}
  const std::vector<std::pair<std::string, std::string>> & teams() const {return teams_;}

private:
  std::vector<std::pair<std::string, std::string>> teams_;
  std::vector<std::pair<std::string, int>> hp_;
  std::map<std::string, double> defeated_at_;
  std::vector<std::pair<std::pair<std::string, std::optional<int>>, double>> last_hit_;
};

}  // namespace sim::combat

#endif  // SIM__COMBAT_HPP_
