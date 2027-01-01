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

#ifndef SIM__LED_PANEL_HPP_
#define SIM__LED_PANEL_HPP_

#include <array>
#include <stdexcept>
#include <string>
#include <string_view>

// The 2027 armor panel's LED grid, same numbers as armor-v5-led.toml in Thornbots/model-training.
namespace sim::led_panel
{

inline constexpr int kCols = 18, kRows = 16;
inline constexpr double kPitchMm = 6.43;
inline constexpr double kWindowWidthMm = 115.3, kWindowHeightMm = 100.2;

using Pattern = std::array<std::string_view, kRows>;

struct Led
{
  double x_mm, y_mm;  // from the window's centre, x right and y up as seen from the front
};

inline bool border(int col, int row)
{
  return col == 0 || col == kCols - 1 || row == 0 || row == kRows - 1;
}

inline Led position(int col, int row)
{
  double x = col - (kCols - 1) / 2.0, y = (kRows - 1) / 2.0 - row;
  if ((col == 0 || col == kCols - 1) && (row == 0 || row == kRows - 1)) {
    x += x > 0 ? -0.5 : 0.5;  // the corner LEDs sit inside the cut corners
    y += y > 0 ? -0.5 : 0.5;
  }
  return {x * kPitchMm, y * kPitchMm};
}

inline const Pattern & pattern(char number)
{
  static constexpr Pattern kOne{
    "..................", "..................", "........###.......", ".......####.......",
    "......#####.......", ".....######.......", ".....##.###.......", "........###.......",
    "........###.......", "........###.......", "........###.......", "........###.......",
    "........###.......", "........###.......", "..................", ".................."};
  static constexpr Pattern kThree{
    "..................", "..................", "......######......", ".....########.....",
    ".....##....##.....", "...........##.....", "...........##.....", ".......#####......",
    ".......#####......", "...........##.....", "...........##.....", ".....##....##.....",
    ".....########.....", "......######......", "..................", ".................."};
  static constexpr Pattern kFour{
    "..................", "..................", "...........##.....", "..........###.....",
    ".........####.....", "........#####.....", ".......##.###.....", "......##..###.....",
    ".....##...###.....", "....##....###.....", "....##########....", "....##########....",
    "..........###.....", "..........###.....", "..................", ".................."};
  static constexpr Pattern kSeven{
    "..................", "..................", ".....########.....", ".....########.....",
    ".....########.....", "..........###.....", "..........###.....", "..........###.....",
    "..........###.....", "..........###.....", "..........###.....", "..........###.....",
    "..........###.....", "..........###.....", "..................", ".................."};
  switch (number) {
    case '1': return kOne;
    case '3': return kThree;
    case '4': return kFour;
    case '7': return kSeven;
  }
  throw std::invalid_argument(std::string("no LED pattern for ") + number);
}

inline bool lit(const Pattern & pattern, int col, int row)
{
  return border(col, row) || pattern.at(row).at(col) == '#';
}

}

#endif
