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
