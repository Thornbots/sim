// Copyright 2026 Thornbots
// Licensed under the Apache License, Version 2.0.

// Reads the team look's armor icon (white on transparent) as per-pixel
// coverage, 0-1: alpha times brightness. Shared by the armor face texture
// tool and the referee HUD so both draw the same mark. see README.md#team-look

#ifndef SIM__ICON_IMAGE_HPP_
#define SIM__ICON_IMAGE_HPP_

#include <stdexcept>
#include <string>
#include <vector>

#include <gz/common/Image.hh>

namespace sim::icon_image
{

struct Coverage
{
  int width = 0, height = 0;
  std::vector<double> value;  // row-major, row 0 at the top
  double at(int x, int y) const {return value[static_cast<size_t>(y * width + x)];}
};

inline Coverage load(const std::string & path)
{
  gz::common::Image image(path);
  Coverage result{static_cast<int>(image.Width()), static_cast<int>(image.Height()), {}};
  if (!image.Valid() || !result.width || !result.height) {
    throw std::runtime_error("cannot read icon " + path);
  }
  const auto rgba = image.RGBAData();
  const auto pixels = static_cast<size_t>(result.width) * result.height;
  if (rgba.size() != 4 * pixels) {
    throw std::runtime_error("cannot decode icon " + path);
  }
  result.value.reserve(pixels);
  for (size_t i = 0; i < rgba.size(); i += 4) {
    result.value.push_back(rgba[i + 3] / 255.0 * (rgba[i] + rgba[i + 1] + rgba[i + 2]) / 765.0);
  }
  return result;
}

}  // namespace sim::icon_image

#endif  // SIM__ICON_IMAGE_HPP_
