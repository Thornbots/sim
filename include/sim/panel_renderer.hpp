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

#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

namespace sim {

struct PanelCamera {
  int width = 960;
  int height = 540;
  double fx = 698.404471;
  double fy = 698.404471;
  double cx = 480.0;
  double cy = 270.0;
};

enum class PanelFace { Sticker, DotMatrix };

struct RenderPanel {
  Eigen::Isometry3d T_cam_panel = Eigen::Isometry3d::Identity();
  int class_id = 0;
  PanelFace face = PanelFace::Sticker;
};

struct PanelProjection {
  std::array<Eigen::Vector2d, 4> keypoints{};
  bool visible = false;
};

struct PanelImage {
  int width;
  int height;
  std::vector<std::uint8_t> rgb8;
  std::vector<std::uint16_t> depth_mm;
  std::vector<PanelProjection> panels;
};

// Optical camera frame: right, down, forward.
PanelImage render_panels(const PanelCamera & camera, const std::vector<RenderPanel> & panels,
  std::uint32_t seed);

}
