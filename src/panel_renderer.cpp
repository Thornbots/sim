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

#include "sim/panel_renderer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>

#include "sim/led_panel.hpp"
#include "sim/normal_noise_model.hpp"

namespace sim {
namespace {
// yolo26s_26_midseason v6 labels both faces at the old bar ends.
constexpr double kHalfSpacing = kNormalBarSpacingM / 2;
constexpr double kHalfLength = kNormalBarLengthM / 2;
constexpr double kHalfWidth = 0.005;
constexpr double kFaceHalfWidth = (0.1258 - 0.012) / 2;
constexpr double kFaceHalfHeight = 0.115 / 2;
constexpr double kFaceZ = 0.002;  // printed face, light bars and LEDs
constexpr double kBodyZ = -0.04;
// 2027 panel housing, m: 141 x 125 x 22 mm, its front 2.5 mm before the LEDs.
const Eigen::Vector3d kHousingMin{-0.0705, -0.0625, kFaceZ + 0.0025 - 0.022};
const Eigen::Vector3d kHousingMax{0.0705, 0.0625, kFaceZ + 0.0025};
constexpr double kSampleStep = 0.003;  // between samples on the panel, m
constexpr int kMaxSamples = 32;        // per pixel side

constexpr std::array<std::array<unsigned char, 7>, 4> kGlyphs{{
  {{4, 12, 4, 4, 4, 4, 14}},
  {{14, 17, 1, 2, 4, 8, 31}},
  {{30, 1, 1, 14, 1, 1, 30}},
  {{15, 16, 16, 14, 1, 1, 30}}
}};

bool glyph(double x, double y, int kind)
{
  const double gx = (x / (2 * kFaceHalfWidth) + 0.5) * 9 - 2;
  const double gy = (0.5 - y / (2 * kFaceHalfHeight)) * 11 - 2;
  const int col = static_cast<int>(std::floor(gx));
  const int row = static_cast<int>(std::floor(gy));
  return col >= 0 && col < 5 && row >= 0 && row < 7 &&
         (kGlyphs[kind][row] & (1 << (4 - col)));
}

constexpr double kLedSigmaMm = 1.5;
constexpr double kLedExposure = 3.0;   // overexposed, as in the official video of real panels
constexpr double kLedClip = 1.5;

// Unclipped LED brightness at a point on the window, averaged over a sample whose sides on the panel are du and dv. All m.
double led_light(const Eigen::Vector2d & point, const Eigen::Vector2d & du, const Eigen::Vector2d & dv,
  const led_panel::Pattern & pattern)
{
  const Eigen::Vector2d p = point * 1000, u = du * 500, v = dv * 500;
  const Eigen::Matrix2d blur = kLedSigmaMm * kLedSigmaMm * Eigen::Matrix2d::Identity() +
    u * u.transpose() + v * v.transpose();
  const Eigen::Matrix2d inverse = blur.inverse();
  const double reach_x = 3.5 * std::sqrt(blur(0, 0)) / led_panel::kPitchMm + 0.5;
  const double reach_y = 3.5 * std::sqrt(blur(1, 1)) / led_panel::kPitchMm + 0.5;
  const double col = p.x() / led_panel::kPitchMm + (led_panel::kCols - 1) / 2.0;
  const double row = (led_panel::kRows - 1) / 2.0 - p.y() / led_panel::kPitchMm;
  double light = 0.0;
  for (int r = std::max(0, static_cast<int>(std::ceil(row - reach_y)));
    r <= std::min(led_panel::kRows - 1.0, row + reach_y); ++r)
  {
    for (int c = std::max(0, static_cast<int>(std::ceil(col - reach_x)));
      c <= std::min(led_panel::kCols - 1.0, col + reach_x); ++c)
    {
      if (!led_panel::lit(pattern, c, r)) {continue;}
      const auto at = led_panel::position(c, r);
      const Eigen::Vector2d d = p - Eigen::Vector2d(at.x_mm, at.y_mm);
      light += std::exp(-d.dot(inverse * d) / 2);
    }
  }
  return kLedExposure * kLedSigmaMm * kLedSigmaMm / std::sqrt(blur.determinant()) * light;
}

struct Sample
{
  double depth = std::numeric_limits<double>::infinity();
  bool solid = false, target = false;  // target: the face or a light bar
  Eigen::Vector3d color = Eigen::Vector3d::Zero();
  double led = 0.0;
};

class PanelShader
{
public:
  PanelShader(const PanelCamera & camera, const RenderPanel & panel, const Eigen::Vector3d & team)
  : camera_(camera), panel_(panel), team_(team), led_(panel.face == PanelFace::DotMatrix),
    eye_(panel.T_cam_panel.inverse().translation()), to_panel_(panel.T_cam_panel.linear().transpose())
  {
    const Eigen::Vector3d center = panel.T_cam_panel.translation() / panel.T_cam_panel.translation().z();
    const Eigen::Vector2d p = at(center, kFaceZ).head<2>();
    nu_ = samples((at(center + Eigen::Vector3d(1 / camera.fx, 0, 0), kFaceZ).head<2>() - p).norm());
    nv_ = samples((at(center + Eigen::Vector3d(0, 1 / camera.fy, 0), kFaceZ).head<2>() - p).norm());
  }

  int nu() const {return nu_;}
  int nv() const {return nv_;}

  // ray has z = 1, so distances along it are depths.
  Sample shade(const Eigen::Vector3d & ray) const
  {
    Sample sample;
    const Eigen::Vector3d way = to_panel_ * ray;
    if (way.z() > -1e-9) {return led_ ? housing(way) : sample;}
    const Eigen::Vector3d body = at(ray, kBodyZ), f = at(ray, kFaceZ);
    if (std::abs(body.x()) <= 0.23 && std::abs(body.y()) <= 0.20) {
      sample = {(kBodyZ - eye_.z()) / way.z(), true, false, {43, 43 * 1.05, 43 * 1.15}, 0.0};
    }
    const double face_depth = (kFaceZ - eye_.z()) / way.z();
    if (led_) {
      const double half_width = led_panel::kWindowWidthMm / 2000, half_height = led_panel::kWindowHeightMm / 2000;
      const auto in_window = [&](const Eigen::Vector3d & p) {
          return std::abs(p.x()) <= half_width && std::abs(p.y()) <= half_height;
        };
      if (in_window(f) && in_window(at(ray, kHousingMax.z()))) {
        const Eigen::Vector2d p = f.head<2>();
        const Eigen::Vector2d du = at(ray + Eigen::Vector3d(1 / (camera_.fx * nu_), 0, 0), kFaceZ).head<2>() - p;
        const Eigen::Vector2d dv = at(ray + Eigen::Vector3d(0, 1 / (camera_.fy * nv_), 0), kFaceZ).head<2>() - p;
        return {face_depth, true, true, {6, 6, 6},
          led_light(p, du, dv, led_panel::pattern("1437"[panel_.class_id % 4]))};
      }
      const Sample side = housing(way);
      return side.solid ? side : sample;
    }
    const bool face = std::abs(f.x()) <= kFaceHalfWidth && std::abs(f.y()) <= kFaceHalfHeight;
    const double dx = std::max(0.0, std::abs(std::abs(f.x()) - kHalfSpacing) - kHalfWidth);
    const double dy = std::max(0.0, std::abs(f.y()) - kHalfLength);
    const double distance = std::hypot(dx, dy);
    if (face) {
      const bool lit = glyph(f.x(), f.y(), panel_.class_id % 4);
      const double value = lit ? 225 : 17;
      sample = {face_depth, true, true, {value, value, value * (lit ? 1.0 : 1.15)}, 0.0};
    } else if (std::abs(f.x()) <= 0.075 && std::abs(f.y()) <= 0.068) {
      sample = {face_depth, true, false, {25, 25 * 1.05, 25 * 1.15}, 0.0};
    }
    if (distance == 0) {
      const double core = std::abs(std::abs(f.x()) - kHalfSpacing) < 0.002 ? 100 : 0;
      sample = {face_depth, true, true, team_ + Eigen::Vector3d::Constant(core), 0.0};
    } else if (distance < 0.014) {
      sample.color += 0.65 * std::exp(-distance / 0.004) * team_;
      sample.depth = std::min(sample.depth, face_depth);
    }
    sample.color = sample.color.cwiseMin(255);
    return sample;
  }

private:
  static int samples(double footprint)
  {
    return static_cast<int>(std::clamp(std::ceil(footprint / kSampleStep), 1.0, static_cast<double>(kMaxSamples)));
  }

  Eigen::Vector3d at(const Eigen::Vector3d & ray, double z) const
  {
    const Eigen::Vector3d way = to_panel_ * ray;
    return eye_ + (z - eye_.z()) / way.z() * way;
  }

  Sample housing(const Eigen::Vector3d & way) const
  {
    const Eigen::Array3d a = (kHousingMin - eye_).array() / way.array();
    const Eigen::Array3d b = (kHousingMax - eye_).array() / way.array();
    const double in = a.min(b).maxCoeff(), out = a.max(b).minCoeff();
    if (!(in <= out && in > 0)) {return {};}
    return {in, true, false, {25, 25 * 1.05, 25 * 1.15}, 0.0};
  }

  const PanelCamera & camera_;
  const RenderPanel & panel_;
  Eigen::Vector3d team_;
  bool led_;
  Eigen::Vector3d eye_;
  Eigen::Matrix3d to_panel_;
  int nu_ = 1, nv_ = 1;
};

std::uint8_t channel(double value)
{
  return static_cast<std::uint8_t>(std::clamp(value, 0.0, 255.0));
}

Eigen::Vector2d project(const PanelCamera & camera, const Eigen::Vector3d & p)
{
  return {camera.fx * p.x() / p.z() + camera.cx, camera.fy * p.y() / p.z() + camera.cy};
}
}

PanelImage render_panels(const PanelCamera & camera, const std::vector<RenderPanel> & panels,
  std::uint32_t seed)
{
  if (camera.width <= 0 || camera.height <= 0 || !(camera.fx > 0 && camera.fy > 0) || !std::isfinite(camera.fx) ||
    !std::isfinite(camera.fy) || !std::isfinite(camera.cx) || !std::isfinite(camera.cy))
  {
    throw std::invalid_argument("invalid camera intrinsics");
  }
  const int width = camera.width;
  const int height = camera.height;
  PanelImage image{width, height, {}, {}, {}};
  image.rgb8.resize(width * height * 3);
  image.depth_mm.assign(width * height, 0);
  image.panels.resize(panels.size());
  std::vector<double> zbuffer(width * height, std::numeric_limits<double>::infinity());
  std::vector<std::size_t> owner(width * height, panels.size());
  std::mt19937 rng(seed);
  const int noise_width = (width - 1) / 40 + 2;
  const int noise_height = (height - 1) / 40 + 2;
  std::vector<int> noise(noise_width * noise_height);
  for (auto & n : noise) {n = static_cast<int>(rng() % 21) - 10;}
  for (int v = 0; v < height; ++v) {
    for (int u = 0; u < width; ++u) {
      const int x = u / 40;
      const int y = v / 40;
      const double tx = (u % 40) / 40.0;
      const double ty = (v % 40) / 40.0;
      const double n = (1 - ty) * ((1 - tx) * noise[y * noise_width + x] +
        tx * noise[y * noise_width + x + 1]) + ty * ((1 - tx) * noise[(y + 1) * noise_width + x] +
        tx * noise[(y + 1) * noise_width + x + 1]);
      const double base = 30.0 + 18.0 * v / height + n;
      const auto i = static_cast<std::size_t>((v * width + u) * 3);
      image.rgb8[i] = channel(base * 0.9);
      image.rgb8[i + 1] = channel(base);
      image.rgb8[i + 2] = channel(base * 1.1);
    }
  }
  std::vector<std::size_t> order(panels.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return panels[a].T_cam_panel.translation().z() > panels[b].T_cam_panel.translation().z();
  });
  const std::array<Eigen::Vector3d, 4> corners{{
    {-kHalfSpacing, kHalfLength, kFaceZ}, {kHalfSpacing, kHalfLength, kFaceZ},
    {kHalfSpacing, -kHalfLength, kFaceZ}, {-kHalfSpacing, -kHalfLength, kFaceZ}}};
  for (const auto index : order) {
    const auto & panel = panels[index];
    if (panel.class_id < 0 || panel.class_id > 7 ||
      !panel.T_cam_panel.matrix().allFinite()) {continue;}
    const Eigen::Vector3d normal = panel.T_cam_panel.linear().col(2);
    const Eigen::Vector3d origin = panel.T_cam_panel.translation();
    if (normal.dot(origin) >= 0) {continue;}
    auto & projection = image.panels[index];
    bool in_front = true;
    for (std::size_t k = 0; k < corners.size(); ++k) {
      const Eigen::Vector3d p = panel.T_cam_panel * corners[k];
      if (p.z() <= 1e-6) {in_front = false; break;}
      projection.keypoints[k] = project(camera, p);
    }
    if (!in_front) {continue;}
    std::sort(projection.keypoints.begin(), projection.keypoints.end(),
      [](const auto & a, const auto & b) {return a.y() < b.y();});
    if (projection.keypoints[0].x() > projection.keypoints[1].x()) {
      std::swap(projection.keypoints[0], projection.keypoints[1]);
    }
    if (projection.keypoints[2].x() < projection.keypoints[3].x()) {
      std::swap(projection.keypoints[2], projection.keypoints[3]);
    }
    const Eigen::Vector3d team = panel.class_id < 4 ? Eigen::Vector3d(40, 120, 255) : Eigen::Vector3d(255, 40, 40);
    const PanelShader shader(camera, panel, team);
    double min_x = width, max_x = 0, min_y = height, max_y = 0;
    for (double x : {-0.23, 0.23}) {
      for (double y : {-0.20, 0.20}) {
        for (double z : {kBodyZ, kHousingMax.z()}) {
          const auto p = panel.T_cam_panel * Eigen::Vector3d(x, y, z);
          if (p.z() <= 0.01) {
            min_x = 0; max_x = width; min_y = 0; max_y = height;
            continue;
          }
          const auto uv = project(camera, p);
          min_x = std::min(min_x, uv.x()); max_x = std::max(max_x, uv.x());
          min_y = std::min(min_y, uv.y()); max_y = std::max(max_y, uv.y());
        }
      }
    }
    const int u0 = static_cast<int>(std::clamp(std::floor(min_x) - 2, 0.0, static_cast<double>(width)));
    const int u1 = static_cast<int>(std::clamp(std::ceil(max_x) + 2, 0.0, static_cast<double>(width)));
    const int v0 = static_cast<int>(std::clamp(std::floor(min_y) - 2, 0.0, static_cast<double>(height)));
    const int v1 = static_cast<int>(std::clamp(std::ceil(max_y) + 2, 0.0, static_cast<double>(height)));
    for (int v = v0; v < v1; ++v) {
      for (int u = u0; u < u1; ++u) {
        const auto pixel = static_cast<std::size_t>(v * width + u);
        const auto ray = [&](double x, double y) {
            return Eigen::Vector3d((u + x - camera.cx) / camera.fx, (v + y - camera.cy) / camera.fy, 1.0);
          };
        Eigen::Vector3d color = Eigen::Vector3d::Zero();
        double led = 0.0, covered = 0.0;
        bool target = false;
        for (int j = 0; j < shader.nv(); ++j) {
          for (int i = 0; i < shader.nu(); ++i) {
            const auto sample = shader.shade(ray((i + 0.5) / shader.nu(), (j + 0.5) / shader.nv()));
            if (sample.depth >= zbuffer[pixel]) {continue;}
            color += sample.color;
            led += sample.led;
            covered += sample.solid;
            target = target || sample.target;
          }
        }
        const double share = 1.0 / (shader.nu() * shader.nv());
        color = color * share + std::min(led * share, kLedClip) * team;
        for (int c = 0; c < 3; ++c) {
          auto & value = image.rgb8[pixel * 3 + c];
          value = channel((1 - covered * share) * value + color[c]);
        }
        const auto center = shader.shade(ray(0.5, 0.5));
        if (center.solid && center.depth < zbuffer[pixel]) {
          zbuffer[pixel] = center.depth;
          image.depth_mm[pixel] = static_cast<std::uint16_t>(
            std::clamp(std::round(center.depth * 1000), 1.0, 65535.0));
          owner[pixel] = panels.size();
        }
        if (target) {owner[pixel] = index;}
      }
    }
  }
  for (const auto index : owner) {
    if (index < panels.size()) {image.panels[index].visible = true;}
  }
  return image;
}
}
