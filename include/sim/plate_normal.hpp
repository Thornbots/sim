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

#ifndef SIM__PLATE_NORMAL_HPP_
#define SIM__PLATE_NORMAL_HPP_

#include <array>
#include <optional>

#include <Eigen/Core>

#include "sim/normal_noise_model.hpp"

namespace sim
{

struct PlateNormal
{
  Eigen::Vector3d normal;  // unit, outward, camera body frame (x forward, y left, z up)
  double yaw_std;          // rad
};

// right and up: unit vectors as seen from the camera. pixel_noise: x, y of the TL, TR, BR, BL
// bar ends. Empty when roi_depth_node would publish no normal.
std::optional<PlateNormal> measure_plate_normal(
  const Eigen::Vector3d & center, const Eigen::Vector3d & right, const Eigen::Vector3d & up,
  const std::array<double, 8> & pixel_noise, double px_std, double floor_rad,
  const PlateBars & assumed, const PlateBars & real);

inline std::optional<PlateNormal> measure_plate_normal(
  const Eigen::Vector3d & center, const Eigen::Vector3d & right, const Eigen::Vector3d & up,
  const std::array<double, 8> & pixel_noise, double px_std, double floor_rad,
  const PlateBars & bars)
{
  return measure_plate_normal(center, right, up, pixel_noise, px_std, floor_rad, bars, bars);
}

}

#endif
