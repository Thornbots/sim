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
#include <cmath>

#include "sim/mcb_firmware.hpp"

namespace sim::mcb_aim_fixture {
namespace hw = sim::mcb_firmware;
// Reference aim maths, kept independent of the planner under test.
inline std::array<double, 10> aligned_readings(double x = 3, double y = 1,
                                               double z = .2) {
  const double k = std::nearbyint(std::atan2(-y, -x) / (hw::kPi / 2));
  x += .25 * std::cos(k * hw::kPi / 2);
  y += .25 * std::sin(k * hw::kPi / 2);
  const double range = std::hypot(x, y);
  double pitch = 0;
  for (int i = 0; i < 10; ++i) {
    const double forward = .173 * std::cos(pitch), up = -.173 * std::sin(pitch);
    const double vh = 23 * std::cos(pitch + .024),
                 vz = -23 * std::sin(pitch + .024);
    const double t = std::expm1(.02 * (range - forward)) / (.02 * vh);
    pitch += (up + vz * t - 9.80665 * t * t / 2 > z - .4035 ? 1 : -1) *
             hw::kPi / (4 << i);
  }
  std::array<double, 10> out{};
  out[4] = std::atan2(y, x) + std::asin(-0.0019 / range) - hw::kStartYaw;
  out[8] = pitch;
  return out;
}
inline void prepare_alignment(hw::Firmware& firmware, const hw::Referee& ref) {
  firmware.step(1, {}, ref);
  sim::mcb_motor::Plant plant;
  for (double angle : {4.5, 3.0, 1.5, 0.0, -.78}) {
    auto feedback = plant.feedback({}, 0, 0, 0, 0);
    feedback[1] = sim::mcb_motor::packet(-angle, 0, 0);
    firmware.step(1, {}, ref, feedback);
  }
}
}  // namespace sim::mcb_aim_fixture
