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

#ifndef SIM__MATCH_SCENARIO_HPP_
#define SIM__MATCH_SCENARIO_HPP_
#include <array>
#include <map>
#include <string>
#include <vector>
namespace sim::match_scenario {
using Point = std::array<double, 2>;
using Route = std::vector<Point>;
struct ParkedPath {
  double path_angle_deg, center_x, half_width;
};
const std::map<std::string, ParkedPath> &parked_paths();
const std::map<std::string, Route> &routes();
const std::map<std::string, std::string> &teams();
const std::map<std::string, std::string> &roles();
constexpr double kRouteAccel = 2.0, kRouteSpeed = 2.0;
constexpr double kMatchParkDurationS = 0.5;
constexpr Point kCenter{0.6, -1.8};
constexpr double kCenterZoneY = -2.3, kCenterHalfWidth = 1.8, kCenterHalfHeight = 1.0;
constexpr double kSpinRadius = 0.42, kSquareHalf = 0.30;
bool in_center_zone(double x, double y);
double leg_duration(double length, double speed = kRouteSpeed,
                    double accel = kRouteAccel);
double route_duration(const Route &points, double speed = kRouteSpeed);
struct RouteSample {
  Point position, velocity;
  bool finished;
};
RouteSample sample_route(const Route &points, double seconds,
                         double speed = kRouteSpeed);
double ingress_duration(const std::string &stage = "mcb_drive");
double match_duration(const std::string &stage = "mcb_drive");
struct MatchSample {
  Point position, velocity;
  double spin;
  std::string segment;
};
MatchSample sample_match(double seconds,
                         const std::string &stage = "mcb_drive");
struct RobotSample {
  Point position, velocity;
  double yaw, spin;
};
RobotSample sample_robot(const std::string &name, double seconds,
                         const std::string &stage = "mcb_match");
}
#endif
