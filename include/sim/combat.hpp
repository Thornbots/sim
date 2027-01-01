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
constexpr double kMuzzleSpeed = 23.0;  // m/s
// rad
constexpr double kShotPitchDownBias = 0.024;
constexpr double kGhostHullScale = 0.65;
constexpr double kStepS = 0.01;
constexpr double kFlightS = 0.5;
constexpr double kPanelWidth = 0.141;
constexpr double kPanelHeight = 0.125;

Eigen::Matrix4d pose_matrix(
  const Eigen::Vector3d & position, const Eigen::Quaterniond & orientation);
Eigen::Matrix4d armor_offset(
  const Eigen::Vector3d & position, const Eigen::Vector3d & rpy);
Mesh transform_mesh(const Mesh & mesh, const Eigen::Matrix4d & transform);
Mesh load_stl(const std::filesystem::path & path);
Mesh load_field(const std::filesystem::path & share);
std::optional<double> segment_mesh_hit(
  const Eigen::Vector3d & start, const Eigen::Vector3d & end, const Mesh & triangles);
std::optional<double> segment_panel_hit(
  const Eigen::Vector3d & start, const Eigen::Vector3d & end, const Eigen::Matrix4d & panel);

// point: panel axes, y to the right of a shooter facing the panel, z up its face.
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
  // The front-side panel-plane crossing nearest a panel centre, up to the impact.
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
  static constexpr int kStartHp = 400;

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

}

#endif
