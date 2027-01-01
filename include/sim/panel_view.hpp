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

// The camera frame is REP-103 (`camera` link). A panel's face is its link's y-z plane, outward +x.

#ifndef SIM__PANEL_VIEW_HPP_
#define SIM__PANEL_VIEW_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include <Eigen/Geometry>

namespace sim
{

struct Intrinsics
{
  double fx, fy, cx, cy;
  int width, height;
};

struct PanelBox
{
  double u, v, w, h;  // box centre and size, image pixels
  double cu, cv;  // the panel centre's pixel
  double depth;  // camera x of the panel's centre, m
};

inline std::optional<PanelBox> view_panel(
  const Eigen::Isometry3d & camera_T_panel, double width, double height,
  const Intrinsics & k, double half_angle, double near = 0.1)
{
  const Eigen::Vector3d centre = camera_T_panel.translation();
  const Eigen::Vector3d normal = camera_T_panel.linear().col(0);
  if (centre.x() < near || normal.dot(-centre.normalized()) < std::cos(half_angle)) {
    return std::nullopt;
  }
  auto project = [&k](const Eigen::Vector3d & p) {
      return Eigen::Vector2d(k.cx - k.fx * p.y() / p.x(), k.cy - k.fy * p.z() / p.x());
    };
  const Eigen::Vector2d c = project(centre);
  if (c.x() < 0.0 || c.x() >= k.width || c.y() < 0.0 || c.y() >= k.height) {
    return std::nullopt;
  }
  double u0 = c.x(), u1 = c.x(), v0 = c.y(), v1 = c.y();
  for (double sy : {-0.5, 0.5}) {
    for (double sz : {-0.5, 0.5}) {
      const Eigen::Vector3d corner = camera_T_panel * Eigen::Vector3d(0.0, sy * width, sz * height);
      if (corner.x() < near) {
        return std::nullopt;
      }
      const Eigen::Vector2d p = project(corner);
      u0 = std::min(u0, p.x());
      u1 = std::max(u1, p.x());
      v0 = std::min(v0, p.y());
      v1 = std::max(v1, p.y());
    }
  }
  u0 = std::max(u0, 0.0);
  v0 = std::max(v0, 0.0);
  u1 = std::min(u1, static_cast<double>(k.width));
  v1 = std::min(v1, static_cast<double>(k.height));
  return PanelBox{(u0 + u1) / 2.0, (v0 + v1) / 2.0, u1 - u0, v1 - v0, c.x(), c.y(), centre.x()};
}

// TL, TR, BR, BL as the camera sees them (PanelDetection.msg's order). The panel faces back
// along its +x, so the camera's left is the panel's -y.
inline std::array<Eigen::Vector3d, 4> panel_corners(
  const Eigen::Isometry3d & camera_T_panel, double width, double height)
{
  const double w = width / 2.0, h = height / 2.0;
  return {camera_T_panel * Eigen::Vector3d(0.0, -w, h), camera_T_panel * Eigen::Vector3d(0.0, w, h),
    camera_T_panel * Eigen::Vector3d(0.0, w, -h), camera_T_panel * Eigen::Vector3d(0.0, -w, -h)};
}

inline Eigen::Isometry3d interpolate(
  double t0, const Eigen::Isometry3d & a, double t1, const Eigen::Isometry3d & b, double t)
{
  const double f = t1 > t0 ? std::clamp((t - t0) / (t1 - t0), 0.0, 1.0) : 1.0;
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = (1.0 - f) * a.translation() + f * b.translation();
  out.linear() = Eigen::Quaterniond(a.linear()).slerp(f, Eigen::Quaterniond(b.linear()))
    .toRotationMatrix();
  return out;
}

}

#endif
