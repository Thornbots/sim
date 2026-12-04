// Copyright 2026 Thornbots
// Licensed under the Apache License, Version 2.0.

// Writes the team look's armor face texture at build time: the armor sticker
// icon (white on transparent) as a white mark on a black 135 x 125 mm face.
// Without the icon file it draws the robot number instead, so the model
// renders either way. see README.md#team-look

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <gz/common/Image.hh>

#include "sim/icon_image.hpp"
#include "sim/referee_hud.hpp"

int main(int argc, char ** argv)
{
  if (argc != 4 || std::string(argv[2]).size() != 1) {
    std::cerr << "usage: armor_face_texture <icon.png> <fallback digit> <out.png>\n";
    return 2;
  }
  const char fallback = argv[2][0];
  constexpr int kWidth = 270, kHeight = 250;  // 2 px per mm
  constexpr double kFace = 0.04;               // black screen, a little lifted
  std::vector<double> white(kWidth * kHeight, 0.0);
  if (std::filesystem::exists(argv[1])) {
    const auto icon = sim::icon_image::load(argv[1]);
    const int w = icon.width, h = icon.height;
    // Fit the icon into 85% of the face height, centred; nearest sampling.
    const double scale = 0.85 * kHeight / std::max(w, h);
    const int x0 = static_cast<int>((kWidth - w * scale) / 2);
    const int y0 = static_cast<int>((kHeight - h * scale) / 2);
    for (int y = 0; y < kHeight; ++y) {
      for (int x = 0; x < kWidth; ++x) {
        const int sx = static_cast<int>((x - x0) / scale), sy = static_cast<int>((y - y0) / scale);
        if (sx < 0 || sy < 0 || sx >= w || sy >= h) {continue;}
        white[static_cast<size_t>(y * kWidth + x)] = icon.at(sx, sy);
      }
    }
  } else {
    std::cout << "armor_face_texture: no " << argv[1] << "; drawing robot number " << fallback <<
      "\n";
    const auto & number = sim::referee_hud::digit(fallback);
    const int cell = kHeight * 6 / 10 / number.height;
    const int x0 = (kWidth - number.width * cell) / 2, y0 = (kHeight - number.height * cell) / 2;
    for (int y = 0; y < number.height * cell; ++y) {
      for (int x = 0; x < number.width * cell; ++x) {
        if (number.at(x / cell, y / cell)) {white[static_cast<size_t>((y0 + y) * kWidth + x0 + x)] = 1;}
      }
    }
  }
  std::vector<unsigned char> rgb;
  for (double v : white) {
    const auto level = static_cast<unsigned char>(255 * (kFace + (1 - kFace) * v));
    rgb.insert(rgb.end(), {level, level, level});
  }
  gz::common::Image out;
  out.SetFromData(rgb.data(), kWidth, kHeight, gz::common::Image::RGB_INT8);
  out.SavePNG(argv[3]);
  if (!std::filesystem::exists(argv[3])) {
    std::cerr << "could not write " << argv[3] << "\n";
    return 1;
  }
  return 0;
}
