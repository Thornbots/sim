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

// A plate normal as roi_depth_node would publish it: the plate's four light-bar
// ends in the robot's 960x540 colour stream with pixel noise, through that node's own
// IPPE solve, noise model and flip check (Realsense_ROI_Depth_Rectifier/src/plate_pose.cpp,
// compiled from the checkout). See README.md#target-driver--cv-target-emulator.

#ifndef SIM__PLATE_NORMAL_HPP_
#define SIM__PLATE_NORMAL_HPP_

#include <array>
#include <optional>

#include <Eigen/Core>

namespace sim
{

struct PlateNormal
{
  Eigen::Vector3d normal;  // unit, outward, camera body frame (x forward, y left, z up)
  double yaw_std;          // the node's normal_yaw_std, rad
};

// center, right and up describe the plate in the camera body frame, right and up as
// unit vectors seen from the camera. pixel_noise is x, y for the TL, TR, BR, BL bar ends;
// px_std is the noise the node assumes. Empty when the node would withhold the normal:
// an unresolved IPPE flip, a rejected solve, or a bar end outside the colour image.
std::optional<PlateNormal> measure_plate_normal(
  const Eigen::Vector3d & center, const Eigen::Vector3d & right, const Eigen::Vector3d & up,
  const std::array<double, 8> & pixel_noise, double px_std, double floor_rad);

}  // namespace sim

#endif  // SIM__PLATE_NORMAL_HPP_
