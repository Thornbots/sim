// Copyright 2026 Thornbots
// Licensed under the Apache License, Version 2.0.

// Geometry of the referee HUD the match draws above each robot: a team-colour
// badge with the role's armor sticker, the referee HP as a team-colour bar and as
// digits. Shapes are camera-facing triangles in world metres, scaled with
// distance so they keep a constant size on screen. Free of ROS and gz so it
// can be unit tested; src/referee_hud.cpp publishes it. see README.md#referee-hud

#ifndef SIM__REFEREE_HUD_HPP_
#define SIM__REFEREE_HUD_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace sim::referee_hud
{

using Vector3 = Eigen::Vector3d;
using Rgba = std::array<float, 4>;

// A binary mask, row 0 at the top: the lit (white) pixels of the icon image.
struct Mask
{
  int width = 0, height = 0;
  std::vector<bool> lit;  // width * height, row-major
  bool at(int x, int y) const {return lit[static_cast<size_t>(y * width + x)];}
};

// Cell rectangles {x0, y0, x1, y1} (x1, y1 exclusive) that tile the lit
// pixels without gaps: one per horizontal run, merged down while identical.
inline std::vector<std::array<int, 4>> rectangles(const Mask & mask)
{
  std::vector<std::array<int, 4>> open, done;
  for (int y = 0; y <= mask.height; ++y) {
    std::vector<std::array<int, 4>> runs;
    for (int x = 0; y < mask.height && x < mask.width; ) {
      if (!mask.at(x, y)) {++x; continue;}
      int end = x;
      while (end < mask.width && mask.at(end, y)) {++end;}
      runs.push_back({x, y, end, y + 1});
      x = end;
    }
    std::vector<std::array<int, 4>> next;
    for (auto run : runs) {
      const auto above = std::find_if(open.begin(), open.end(), [&](const auto & r) {
            return r[0] == run[0] && r[2] == run[2];
          });
      if (above != open.end()) {
        run[1] = (*above)[1];
        open.erase(above);
      }
      next.push_back(run);
    }
    done.insert(done.end(), open.begin(), open.end());
    open = next;
  }
  return done;
}

// Each role's robot number, shown where its sticker file is missing.
inline char fallback_number(const std::string & role)
{
  if (role == "sentry") {return '7';}
  if (role == "standard") {return '3';}
  throw std::invalid_argument("unknown role: " + role);
}

// Lit main Light Indicator segments for an HP, of `segments`: rounds up, so
// any HP left keeps one lit and only 0 HP is dark.
inline int lit_segments(int hp, int max_hp, int segments)
{
  if (hp <= 0) {return 0;}
  return std::min(segments, static_cast<int>(std::ceil(static_cast<double>(hp) * segments / max_hp)));
}

// 3x5 block digits for the HP readout; cells touch, so strokes are solid.
inline const Mask & digit(char c)
{
  static const std::array<std::array<const char *, 5>, 10> kRows = {{
    {"###", "#.#", "#.#", "#.#", "###"}, {".#.", "##.", ".#.", ".#.", "###"},
    {"###", "..#", "###", "#..", "###"}, {"###", "..#", "###", "..#", "###"},
    {"#.#", "#.#", "###", "..#", "..#"}, {"###", "#..", "###", "..#", "###"},
    {"###", "#..", "###", "#.#", "###"}, {"###", "..#", ".#.", ".#.", ".#."},
    {"###", "#.#", "###", "#.#", "###"}, {"###", "#.#", "###", "..#", "###"},
  }};
  static const std::array<Mask, 10> kDigits = [] {
      std::array<Mask, 10> result;
      for (size_t d = 0; d < 10; ++d) {
        result[d] = {3, 5, {}};
        for (const char * row : kRows[d]) {
          for (int x = 0; x < 3; ++x) {result[d].lit.push_back(row[x] == '#');}
        }
      }
      return result;
    }();
  if (c < '0' || c > '9') {throw std::invalid_argument(std::string("no digit '") + c + "'");}
  return kDigits[static_cast<size_t>(c - '0')];
}

struct Robot
{
  std::string team;  // "red" or "blue"
  int hp, max_hp;
  Vector3 position;  // chassis root in the world
};

// Camera-facing axes: right and up are unit and orthogonal; eye is the camera.
struct View
{
  Vector3 eye, right, up;
};

struct Settings
{
  double height = 0.85;            // m above the root, clear of the gimbal
  double ref_distance = 6.0;       // m from the eye at which the HUD is drawn at scale 1
  double fallback_distance = 8.0;  // m from the anchor before the GUI reports its camera
  double min_scale = 0.5, max_scale = 2.5;
};

struct Shape
{
  std::string part;
  Rgba rgba;
  std::vector<Vector3> triangles;  // three points per triangle
};

// Team identity colours, the only red and blue the HUD uses.
inline Rgba team_colour(const std::string & team)
{
  if (team == "red") {return {0.92F, 0.16F, 0.16F, 1.F};}
  if (team == "blue") {return {0.16F, 0.47F, 1.F, 1.F};}
  throw std::invalid_argument("unknown team: " + team);
}

// A view looking along a fixed world yaw and downward pitch (rad), as the
// follow camera does, for use before the GUI reports its camera.
inline View fixed_view(double yaw, double pitch, const Vector3 & eye)
{
  const Vector3 forward(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
    -std::sin(pitch));
  const Vector3 right = forward.cross(Vector3::UnitZ()).normalized();
  return {eye, right, right.cross(forward)};
}

// A view looking at `anchor` along a fixed yaw and downward pitch (rad) from
// `distance` metres back, for use before the GUI reports its camera.
inline View fallback_view(double yaw, double pitch, const Vector3 & anchor, double distance)
{
  const Vector3 forward(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
    -std::sin(pitch));
  return fixed_view(yaw, pitch, anchor - distance * forward);
}

// Bar length in metres at scale 1; the fill spans max(hp, 0) / max_hp of it.
constexpr double kBarLength = 0.40;

inline std::vector<Shape> layout(const Robot & robot, const Mask & icon, const View & view,
  const Settings & settings = {})
{
  if (robot.max_hp <= 0) {throw std::invalid_argument("max_hp must be positive");}
  const Vector3 anchor = robot.position + Vector3(0, 0, settings.height);
  const Vector3 to_eye = view.eye - anchor;
  const double distance = to_eye.norm();
  const double scale = std::clamp(distance / settings.ref_distance, settings.min_scale,
      settings.max_scale);
  const Vector3 toward = distance > 0 ? Vector3(to_eye / distance) : Vector3::Zero();
  const bool defeated = robot.hp <= 0;
  const Rgba team = team_colour(robot.team);
  const Rgba white{0.96F, 0.96F, 0.96F, 1.F}, empty{0.22F, 0.23F, 0.26F, 1.F},
  plate{0.05F, 0.06F, 0.08F, 0.85F};
  const Rgba dim_team{0.4F * team[0], 0.4F * team[1], 0.4F * team[2], 1.F};

  // Layers sit a few mm apart toward the eye so they never z-fight.
  const auto quad = [&](Shape & shape, double u0, double v0, double u1, double v1, int layer) {
      const auto at = [&](double u, double v) {
          return Vector3(anchor + scale * (u * view.right + v * view.up + 0.004 * layer * toward));
        };
      const Vector3 a = at(u0, v0), b = at(u1, v0), c = at(u1, v1), d = at(u0, v1);
      shape.triangles.insert(shape.triangles.end(), {a, b, c, a, c, d});
    };
  // A mask drawn cell-for-cell with its top-left corner at (u0, v0).
  const auto draw = [&](Shape & shape, const Mask & mask, double u0, double v0, double cell,
      int layer) {
      for (const auto & r : rectangles(mask)) {
        quad(shape, u0 + r[0] * cell, v0 - r[3] * cell, u0 + r[2] * cell, v0 - r[1] * cell, layer);
      }
    };

  // [badge][bar], centred on the anchor: badge 0.12 m square, bar below the HP digits.
  constexpr double kBadge = 0.12, kGap = 0.02, kMargin = 0.015, kIcon = 0.09;
  const double left = -(kBadge + kGap + kBarLength) / 2, bar0 = left + kBadge + kGap;
  const double bar1 = bar0 + kBarLength;
  std::vector<Shape> shapes;
  Shape back{"plate", plate, {}};
  quad(back, left - kMargin, -kBadge / 2 - kMargin, bar1 + kMargin, kBadge / 2 + kMargin, 0);
  shapes.push_back(back);

  Shape badge{"badge", defeated ? dim_team : team, {}};
  quad(badge, left, -kBadge / 2, left + kBadge, kBadge / 2, 1);
  shapes.push_back(badge);
  if (icon.width > 0 && icon.height > 0) {
    const double cell = kIcon / std::max(icon.width, icon.height);
    Shape symbol{"icon", white, {}};
    draw(symbol, icon, left + (kBadge - icon.width * cell) / 2, icon.height * cell / 2, cell, 2);
    shapes.push_back(symbol);
  }

  constexpr double kBarLow = -0.055, kBarHigh = -0.012, kDigitCell = 0.011;
  Shape gauge{"bar_empty", empty, {}};
  quad(gauge, bar0, kBarLow, bar1, kBarHigh, 1);
  shapes.push_back(gauge);
  const double fraction = std::clamp(static_cast<double>(robot.hp) / robot.max_hp, 0.0, 1.0);
  if (fraction > 0) {
    Shape fill{"bar_fill", team, {}};
    quad(fill, bar0, kBarLow, bar0 + fraction * kBarLength, kBarHigh, 2);
    shapes.push_back(fill);
  }
  Shape hp{"hp", white, {}};
  const std::string text = std::to_string(std::max(robot.hp, 0));
  for (size_t i = 0; i < text.size(); ++i) {
    draw(hp, digit(text[i]), bar0 + i * 4 * kDigitCell, 5 * kDigitCell + 0.002, kDigitCell, 1);
  }
  shapes.push_back(hp);
  return shapes;
}

}  // namespace sim::referee_hud

#endif  // SIM__REFEREE_HUD_HPP_
