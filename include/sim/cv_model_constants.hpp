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

#ifndef SIM__CV_MODEL_CONSTANTS_HPP_
#define SIM__CV_MODEL_CONSTANTS_HPP_
#include <array>
namespace sim::cv_model {
inline constexpr std::array<double, 3> kFastenedRotation{0, 0, 0};
inline constexpr std::array<double, 3> kHeadlinkRotation{0, 0, 0};
inline constexpr std::array<double, 3> kHeadlinkTranslation{0, 0, 0.267503694};
inline constexpr std::array<double, 3> kHeadlinkAxis{0, 0, 1};
inline constexpr std::array<double, 3> kHeadpitchRotation{0, 0, 0};
inline constexpr std::array<double, 3> kHeadpitchTranslation{0, 0, 0.136};
inline constexpr std::array<double, 3> kHeadpitchAxis{0, 1, 0};
inline constexpr std::array<double, 3> kCameraTranslation{0.095699877, 0.0325, 0.055000043};
inline constexpr double kPanelRadiusX = .253729, kPanelRadiusY = .249716,
                        kPanelWidth = .135, kPanelHeight = .125,
                        kPanelNormalAngle = 1.3089969389957472;
}
#endif
