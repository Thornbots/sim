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

#ifndef SIM__NORMAL_NOISE_MODEL_HPP_
#define SIM__NORMAL_NOISE_MODEL_HPP_

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace sim
{

inline constexpr double kNormalFocalPx = 615.0;      // 640x480 colour; the robot streams 960x540
inline constexpr double kNormalBarSpacingM = 0.131;  // armor_geometry.yaml
inline constexpr double kNormalBarLengthM = 0.055;   // armor_geometry.yaml

// The rectangle through the four keypoints, m: plate.light_bar_spacing_m and _length_m.
struct PlateBars
{
  double spacing_m = kNormalBarSpacingM;
  double length_m = kNormalBarLengthM;
};

// normal and to_cam (plate -> camera) in one frame with z up; range in m.
inline double plate_normal_yaw_std(
  const Eigen::Vector3d & normal, const Eigen::Vector3d & to_cam, double range_m,
  double px_std, double floor_rad, const PlateBars & bars)
{
  if (px_std <= 0.0) {return floor_rad;}
  const double theta = std::atan2(normal.y(), normal.x()) - std::atan2(to_cam.y(), to_cam.x());
  const double W = bars.spacing_m, H = bars.length_m;
  const double d_persp = kNormalFocalPx * H * W * std::cos(theta) / (range_m * range_m);
  const double d_width = kNormalFocalPx * W * std::sin(theta) / range_m;
  const double s2 = px_std * px_std;
  const double info = d_persp * d_persp / (4.0 * s2) + d_width * d_width / s2;
  const double sd = info > 0.0 ? 1.0 / std::sqrt(info) : M_PI;
  return std::clamp(sd, floor_rad, M_PI);
}

}

#endif
