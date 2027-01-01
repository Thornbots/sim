// Copyright 2026 Thornbots
// Licensed under the GNU General Public License, version 3 or later.

#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <gz/common/Image.hh>

#include "sim/led_panel.hpp"

int main(int argc, char ** argv)
{
  namespace led = sim::led_panel;
  const std::string team = argc == 4 ? argv[1] : "", number = argc == 4 ? argv[2] : "";
  if ((team != "red" && team != "blue") || number.size() != 1) {
    std::cerr << "usage: armor_face_texture <red|blue> <1|3|4|7> <out.png>\n";
    return 2;
  }
  constexpr double kPxPerMm = 4.0, kLedRadiusMm = 1.5;
  constexpr std::array<unsigned char, 3> kUnlit{6, 6, 7};
  const std::array<unsigned char, 3> lit = team == "red" ?
    std::array<unsigned char, 3>{255, 48, 32} : std::array<unsigned char, 3>{40, 120, 255};
  const int width = static_cast<int>(std::lround(led::kWindowWidthMm * kPxPerMm));
  const int height = static_cast<int>(std::lround(led::kWindowHeightMm * kPxPerMm));
  std::vector<unsigned char> rgb;
  for (int i = 0; i < width * height; ++i) {rgb.insert(rgb.end(), kUnlit.begin(), kUnlit.end());}
  try {
    const auto & pattern = led::pattern(number[0]);
    for (int row = 0; row < led::kRows; ++row) {
      for (int col = 0; col < led::kCols; ++col) {
        if (!led::lit(pattern, col, row)) {continue;}
        const auto at = led::position(col, row);
        const double u = width / 2.0 + at.x_mm * kPxPerMm, v = height / 2.0 - at.y_mm * kPxPerMm;
        const double r = kLedRadiusMm * kPxPerMm;
        for (int y = static_cast<int>(v - r); y <= v + r; ++y) {
          for (int x = static_cast<int>(u - r); x <= u + r; ++x) {
            if (std::hypot(x + 0.5 - u, y + 0.5 - v) > r) {continue;}
            for (size_t c = 0; c < 3; ++c) {
              rgb.at(static_cast<size_t>(y * width + x) * 3 + c) = lit[c];
            }
          }
        }
      }
    }
  } catch (const std::invalid_argument & error) {
    std::cerr << error.what() << "\n";
    return 2;
  }
  gz::common::Image out;
  out.SetFromData(rgb.data(), width, height, gz::common::Image::RGB_INT8);
  out.SavePNG(argv[3]);
  if (!std::filesystem::exists(argv[3])) {
    std::cerr << "could not write " << argv[3] << "\n";
    return 1;
  }
  return 0;
}
