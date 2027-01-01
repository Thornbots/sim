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

#ifndef SIM__DEPTH_MM_HPP_
#define SIM__DEPTH_MM_HPP_

#include <cmath>
#include <cstdint>

namespace sim
{

inline uint16_t metres_to_mm(float m)
{
  const float mm = std::nearbyint(m * 1000.0f);
  if (!std::isfinite(mm) || mm < 0.0f || mm > 65535.0f) {
    return 0;
  }
  return static_cast<uint16_t>(mm);
}

}

#endif
