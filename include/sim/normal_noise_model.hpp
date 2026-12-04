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

// Yaw std of a keypoint-PnP plate normal, as roi_depth_node reports it:
// the same pixel-noise model as roi_depth_query's normalYawStd
// (Realsense_ROI_Depth_Rectifier/src/plate_pose.cpp), on its default
// placeholder plate and the D435 colour focal length. Weak head-on, where
// only bar-length perspective carries yaw. See README.md#target-driver--cv-target-emulator.

#ifndef SIM__NORMAL_NOISE_MODEL_HPP_
#define SIM__NORMAL_NOISE_MODEL_HPP_

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace sim
{

inline constexpr double kNormalFocalPx = 615.0;      // D435 colour, 640x480
inline constexpr double kNormalBarSpacingM = 0.135;  // armor_geometry.yaml
inline constexpr double kNormalBarLengthM = 0.055;   // armor_geometry.yaml

// normal and to_cam (plate -> camera) in one frame with z up; range in m.
inline double plate_normal_yaw_std(
  const Eigen::Vector3d & normal, const Eigen::Vector3d & to_cam, double range_m,
  double px_std, double floor_rad)
{
  if (px_std <= 0.0) {return floor_rad;}
  const double theta = std::atan2(normal.y(), normal.x()) - std::atan2(to_cam.y(), to_cam.x());
  const double W = kNormalBarSpacingM, H = kNormalBarLengthM;
  const double d_persp = kNormalFocalPx * H * W * std::cos(theta) / (range_m * range_m);
  const double d_width = kNormalFocalPx * W * std::sin(theta) / range_m;
  const double s2 = px_std * px_std;
  const double info = d_persp * d_persp / (4.0 * s2) + d_width * d_width / s2;
  const double sd = info > 0.0 ? 1.0 / std::sqrt(info) : M_PI;
  return std::clamp(sd, floor_rad, M_PI);
}

}  // namespace sim

#endif  // SIM__NORMAL_NOISE_MODEL_HPP_
