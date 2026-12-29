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

#include "sim/plate_normal.hpp"

#include <cmath>

#include <opencv2/core.hpp>

#include "plate_pose.hpp"
#include "sim/normal_noise_model.hpp"

namespace sim
{
namespace
{
// The robot's colour stream (realsense_960x540x60.yaml, D435 field of view). Its network is
// 960 px too, so the node's keypoint_px_std is in these pixels.
constexpr double kWidthPx = 960.0, kHeightPx = 540.0;
const double kFocalPx = kWidthPx / 2.0 / std::tan(1.204277 / 2.0);  // 698 px
constexpr double kMaxReprojErrPx = 3.0;  // roi_depth_node's max_reproj_err_px
}  // namespace

std::optional<PlateNormal> measure_plate_normal(
  const Eigen::Vector3d & center, const Eigen::Vector3d & right, const Eigen::Vector3d & up,
  const std::array<double, 8> & pixel_noise, double px_std, double floor_rad)
{
  const Eigen::Vector3d across = kNormalBarSpacingM / 2.0 * right;
  const Eigen::Vector3d along = kNormalBarLengthM / 2.0 * up;
  const std::array<Eigen::Vector3d, 4> ends{
    center - across + along, center + across + along,
    center + across - along, center - across - along};
  std::array<cv::Point2d, 4> px;
  for (std::size_t i = 0; i < ends.size(); ++i) {
    const Eigen::Vector3d & p = ends[i];
    if (p.x() <= 0.0) {return std::nullopt;}
    // Body to optical: X right is -y, Y down is -z, Z forward is x.
    px[i].x = kWidthPx / 2.0 - kFocalPx * p.y() / p.x() + pixel_noise[2 * i];
    px[i].y = kHeightPx / 2.0 - kFocalPx * p.z() / p.x() + pixel_noise[2 * i + 1];
    if (px[i].x < 0.0 || px[i].x >= kWidthPx || px[i].y < 0.0 || px[i].y >= kHeightPx) {
      return std::nullopt;
    }
  }
  const roi_depth_query::PlateGeometry plate{kNormalBarSpacingM, kNormalBarLengthM};
  const cv::Matx33d K(
    kFocalPx, 0.0, kWidthPx / 2.0, 0.0, kFocalPx, kHeightPx / 2.0, 0.0, 0.0, 1.0);
  const auto pose = roi_depth_query::solvePlatePose(
    px, plate, K, cv::Mat::zeros(1, 5, CV_64F), kMaxReprojErrPx);
  if (!pose.ok || roi_depth_query::plateYawAmbiguous(
      pose, plate, kFocalPx, px_std, floor_rad, kMaxReprojErrPx))
  {
    return std::nullopt;
  }
  const cv::Vec3d n = roi_depth_query::opticalToBody(pose.outwardNormalOptical());
  return PlateNormal{
    {n[0], n[1], n[2]},
    roi_depth_query::plateYawStd(pose, plate, kFocalPx, px_std, floor_rad)};
}

}  // namespace sim
