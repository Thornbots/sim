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

#include "sim/led_panel.hpp"
#include "sim/normal_noise_model.hpp"
#include "sim/panel_renderer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <zlib.h>

namespace {
sim::RenderPanel panel(int id, double z, double yaw = 0.0)
{
  sim::RenderPanel p;
  p.class_id = id;
  p.T_cam_panel.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
  p.T_cam_panel.translation() = Eigen::Vector3d(0, 0, z);
  return p;
}

void append32(std::vector<std::uint8_t> & bytes, std::uint32_t n)
{
  for (int shift = 24; shift >= 0; shift -= 8) {bytes.push_back((n >> shift) & 255);}
}

void chunk(std::vector<std::uint8_t> & png, const char * type,
  const std::vector<std::uint8_t> & data)
{
  append32(png, data.size());
  const auto start = png.size();
  png.insert(png.end(), type, type + 4);
  png.insert(png.end(), data.begin(), data.end());
  append32(png, crc32(0, png.data() + start, png.size() - start));
}

void write_png(const std::string & path, const sim::PanelImage & image)
{
  std::vector<std::uint8_t> raw;
  for (int y = 0; y < image.height; ++y) {
    raw.push_back(0);
    auto begin = image.rgb8.begin() + y * image.width * 3;
    raw.insert(raw.end(), begin, begin + image.width * 3);
  }
  uLongf size = compressBound(raw.size());
  std::vector<std::uint8_t> compressed(size);
  ASSERT_EQ(compress2(compressed.data(), &size, raw.data(), raw.size(), Z_BEST_SPEED), Z_OK);
  compressed.resize(size);
  std::vector<std::uint8_t> png{137, 80, 78, 71, 13, 10, 26, 10};
  std::vector<std::uint8_t> header;
  append32(header, image.width);
  append32(header, image.height);
  header.insert(header.end(), {8, 2, 0, 0, 0});
  chunk(png, "IHDR", header);
  chunk(png, "IDAT", compressed);
  chunk(png, "IEND", {});
  std::ofstream file(path, std::ios::binary);
  file.write(reinterpret_cast<const char *>(png.data()), png.size());
  ASSERT_TRUE(file.good());
}

TEST(PanelRenderer, ProjectionColourAndDepth)
{
  const sim::PanelCamera camera;
  const double w = sim::kNormalBarSpacingM / 2, h = sim::kNormalBarLengthM / 2;
  for (const auto & [id, face] : {
      std::pair{0, sim::PanelFace::Sticker}, std::pair{4, sim::PanelFace::Sticker},
      std::pair{0, sim::PanelFace::DotMatrix}, std::pair{4, sim::PanelFace::DotMatrix}})
  {
    const bool led = face == sim::PanelFace::DotMatrix;
    const double z = 0.002;
    auto p = panel(id, 1.0, 0.2);
    p.face = face;
    const auto image = sim::render_panels(camera, {p}, 7);
    ASSERT_TRUE(image.panels[0].visible);
    const std::array<Eigen::Vector3d, 4> corners{{
      {-w, h, z}, {w, h, z}, {w, -h, z}, {-w, -h, z}}};
    for (std::size_t i = 0; i < corners.size(); ++i) {
      const Eigen::Vector3d q = p.T_cam_panel * corners[i];
      EXPECT_NEAR(image.panels[0].keypoints[i].x(), camera.fx * q.x() / q.z() + camera.cx, 1e-6);
      EXPECT_NEAR(image.panels[0].keypoints[i].y(), camera.fy * q.y() / q.z() + camera.cy, 1e-6);
    }
    const auto edge = sim::led_panel::position(sim::led_panel::kCols - 1, 7);
    const Eigen::Vector3d bar = p.T_cam_panel *
      (led ? Eigen::Vector3d(edge.x_mm / 1000, edge.y_mm / 1000, z) : Eigen::Vector3d(w, 0, z));
    const int u = static_cast<int>(camera.fx * bar.x() / bar.z() + camera.cx);
    const int v = static_cast<int>(camera.fy * bar.y() / bar.z() + camera.cy);
    const auto pixel = (v * image.width + u) * 3;
    const int dominant = id == 0 ? 2 : 0;
    EXPECT_GT(image.rgb8[pixel + dominant], 200);
    EXPECT_GT(image.rgb8[pixel + dominant], image.rgb8[pixel + (dominant == 0 ? 2 : 0)]);
    const int x = static_cast<int>(camera.cx), y = static_cast<int>(camera.cy);
    const Eigen::Vector3d ray((x + 0.5 - camera.cx) / camera.fx,
      (y + 0.5 - camera.cy) / camera.fy, 1);
    const auto normal = p.T_cam_panel.linear().col(2).eval();
    const double depth = (normal.dot(p.T_cam_panel.translation()) + 0.002) / normal.dot(ray);
    EXPECT_NEAR(image.depth_mm[y * image.width + x], depth * 1000, 1.0);
  }
}

TEST(PanelRenderer, LedFaceShowsTheModelsNumbers)
{
  namespace led = sim::led_panel;
  const sim::PanelCamera camera;
  for (int id = 0; id < 8; ++id) {
    auto p = panel(id, 0.25);
    p.face = sim::PanelFace::DotMatrix;
    const auto image = sim::render_panels(camera, {p}, 7);
    const auto & pattern = led::pattern("1437"[id % 4]);
    for (int row = 0; row < led::kRows; ++row) {
      for (int col = 0; col < led::kCols; ++col) {
        const auto at = led::position(col, row);
        const Eigen::Vector3d q = p.T_cam_panel * Eigen::Vector3d(at.x_mm / 1000, at.y_mm / 1000, 0.002);
        const int u = static_cast<int>(camera.fx * q.x() / q.z() + camera.cx);
        const int v = static_cast<int>(camera.fy * q.y() / q.z() + camera.cy);
        const int value = image.rgb8.at((v * image.width + u) * 3 + (id < 4 ? 2 : 0));
        if (led::lit(pattern, col, row)) {
          EXPECT_GT(value, 200) << id << " at " << col << ", " << row;
        } else {
          EXPECT_LT(value, 40) << id << " at " << col << ", " << row;
        }
      }
    }
  }
}

TEST(PanelRenderer, FarLedsBlurWithoutGainingLight)
{
  namespace led = sim::led_panel;
  const sim::PanelCamera camera;
  for (const double yaw : {0.0, M_PI / 4}) {
    auto p = panel(0, 6.0, yaw);
    p.face = sim::PanelFace::DotMatrix;
    const auto image = sim::render_panels(camera, {p}, 7);
    const auto blue = [&](int col, int row) {
        const auto at = led::position(col, row);
        const Eigen::Vector3d q = p.T_cam_panel * Eigen::Vector3d(at.x_mm / 1000, at.y_mm / 1000, 0.002);
        const int u = static_cast<int>(camera.fx * q.x() / q.z() + camera.cx);
        const int v = static_cast<int>(camera.fy * q.y() / q.z() + camera.cy);
        return static_cast<int>(image.rgb8.at((v * image.width + u) * 3 + 2));
      };
    const int stroke = blue(9, 9), border = blue(0, 9), gap = blue(3, 9);
    EXPECT_GT(stroke, 200);
    EXPECT_LT(border, 0.8 * stroke) << "one LED wide against three";
    EXPECT_LT(gap, 0.5 * border);
  }
}

TEST(PanelRenderer, NearlyEdgeOnPanelsShowTheirColour)
{
  const sim::PanelCamera camera;
  for (const auto face : {sim::PanelFace::Sticker, sim::PanelFace::DotMatrix}) {
    for (const double degrees : {-87.0, -80.0, 75.0, 85.0, 87.0}) {
      for (const double x : {0.0, 0.004, 0.008}) {
        auto p = panel(4, 4.0, degrees * M_PI / 180);
        p.face = face;
        p.T_cam_panel.translation().x() = x;
        const auto image = sim::render_panels(camera, {p}, 7);
        EXPECT_TRUE(image.panels[0].visible) << degrees << " at " << x;
        int redness = 0;
        for (std::size_t i = 0; i < image.rgb8.size(); i += 3) {
          redness = std::max(redness, image.rgb8[i] - image.rgb8[i + 2]);
        }
        EXPECT_GT(redness, 15) << degrees << " at " << x;
      }
    }
  }
}

TEST(PanelRenderer, FarStickerKeepsItsStrokes)
{
  const sim::PanelCamera camera;
  for (const int id : {0, 1, 2, 3}) {
    const auto light = [&](double z) {
        const auto image = sim::render_panels(camera, {panel(id, z)}, 7);
        const double half = 0.04 * camera.fx / z;
        double sum = 0;
        for (int v = 0; v < image.height; ++v) {
          for (int u = 0; u < image.width; ++u) {
            if (std::abs(u + 0.5 - camera.cx) < half && std::abs(v + 0.5 - camera.cy) < half * 1.2) {
              sum += std::max(0, image.rgb8[(v * image.width + u) * 3] - 17);
            }
          }
        }
        return sum * z * z;
      };
    EXPECT_NEAR(light(8.0) / light(1.0), 1.0, 0.1) << id;
  }
}

TEST(PanelRenderer, RecessHidesTheNearLedsOfATurnedPanel)
{
  namespace led = sim::led_panel;
  const sim::PanelCamera camera;
  for (const double degrees : {-80.0, 80.0}) {
    auto p = panel(0, 0.4, degrees * M_PI / 180);
    p.face = sim::PanelFace::DotMatrix;
    const auto image = sim::render_panels(camera, {p}, 7);
    const auto blue = [&](int col) {
        const auto at = led::position(col, 7);
        const Eigen::Vector3d q = p.T_cam_panel * Eigen::Vector3d(at.x_mm / 1000, at.y_mm / 1000, 0.002);
        const int u = static_cast<int>(camera.fx * q.x() / q.z() + camera.cx);
        const int v = static_cast<int>(camera.fy * q.y() / q.z() + camera.cy);
        return static_cast<int>(image.rgb8.at((v * image.width + u) * 3 + 2));
      };
    const Eigen::Vector3d left = p.T_cam_panel * Eigen::Vector3d(-0.05, 0, 0);
    const int near = left.z() < p.T_cam_panel.translation().z() ? 0 : led::kCols - 1;
    EXPECT_LT(blue(near), 50) << degrees;
    EXPECT_GT(blue(led::kCols - 1 - near), 150) << degrees;
  }
}

TEST(PanelRenderer, RuntimeDimensions)
{
  sim::PanelCamera camera;
  camera.width = 713;
  camera.height = 397;
  camera.cx = camera.width / 2.0;
  camera.cy = camera.height / 2.0;
  const auto image = sim::render_panels(camera, {panel(0, 1.0)}, 7);
  EXPECT_EQ(image.width, camera.width);
  EXPECT_EQ(image.height, camera.height);
  EXPECT_EQ(image.rgb8.size(), static_cast<std::size_t>(camera.width * camera.height * 3));
  EXPECT_EQ(image.depth_mm.size(), static_cast<std::size_t>(camera.width * camera.height));
  EXPECT_TRUE(image.panels[0].visible);
}

TEST(PanelRenderer, SeedAndExamples)
{
  const sim::PanelCamera camera;
  auto blue = panel(0, 1.0);
  auto red = panel(4, 1.0, 40.0 * M_PI / 180.0);
  red.face = sim::PanelFace::DotMatrix;
  const auto a = sim::render_panels(camera, {blue}, 42);
  const auto b = sim::render_panels(camera, {blue}, 42);
  const auto c = sim::render_panels(camera, {blue}, 43);
  EXPECT_EQ(a.rgb8, b.rgb8);
  EXPECT_EQ(a.depth_mm, b.depth_mm);
  EXPECT_NE(a.rgb8, c.rgb8);
  EXPECT_TRUE(a.rgb8[0] != c.rgb8[0] || a.rgb8[1] != c.rgb8[1] || a.rgb8[2] != c.rgb8[2]);
  write_png("panel_blue.png", a);
  write_png("panel_red.png", sim::render_panels(camera, {red}, 42));
  red.T_cam_panel.translation().x() = 0.05;
  red.T_cam_panel.translation().z() = 0.8;
  const auto overlap = sim::render_panels(camera, {blue, red}, 42);
  const auto reverse = sim::render_panels(camera, {red, blue}, 42);
  EXPECT_EQ(overlap.rgb8, reverse.rgb8);
  EXPECT_EQ(overlap.depth_mm, reverse.depth_mm);
  write_png("panel_overlap.png", overlap);
}
}  // namespace
