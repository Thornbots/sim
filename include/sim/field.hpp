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
