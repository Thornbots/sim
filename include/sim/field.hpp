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
#include <filesystem>
#include <string>

// Keep in step with sim/field.py; no test compares them.
namespace sim::field
{
inline constexpr char kWorld[] = "field";
inline constexpr std::array<double, 2> kRedStart{-5.25, -3.0}, kBlueStart{5.25, -3.0};
inline constexpr std::array<double, 2> kLoopCentre{1.55, -1.0};

inline std::string world_path(const std::string & suffix)
{
  return std::string("/world/") + kWorld + "/" + suffix;
}

std::filesystem::path default_world(const std::filesystem::path & share);
}
