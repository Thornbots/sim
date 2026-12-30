// Copyright 2026 Thornbots. SPDX-License-Identifier: Apache-2.0
#ifndef SIM__GYRO_COUNTS_HPP_
#define SIM__GYRO_COUNTS_HPP_
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace sim {
// BMI088 gyro counts at +-2000 deg/s, with each axis's rounding remainder carried
// into its next sample. The firmware integrates these into heading, so plain
// rounding would hide any rate under half a count (0.03 deg/s) for good (sim#215).
// One object per board boot: a restarted board starts with no remainder.
class GyroCounts {
public:
  static constexpr double kPerRadS = 32767 / (2000 * 3.14159265358979323846 / 180);

  std::array<int16_t, 3> sample(const std::array<double, 3> &rad_s) {
    for (const double rate : rad_s)
      if (!std::isfinite(rate)) throw std::invalid_argument("Gyro rate is not finite");
    std::array<int16_t, 3> counts{};
    for (size_t axis = 0; axis < counts.size(); ++axis) {
      const double wanted = rad_s[axis] * kPerRadS + remainder_[axis];
      const double sent = std::clamp(std::round(wanted), -32768.0, 32767.0);
      // Past full scale the sensor loses the rest; it must not come back later.
      const double left = wanted - sent;
      remainder_[axis] = std::abs(left) <= 0.5 ? left : 0;
      counts[axis] = static_cast<int16_t>(sent);
    }
    return counts;
  }

private:
  std::array<double, 3> remainder_{};
};
}  // namespace sim
#endif  // SIM__GYRO_COUNTS_HPP_
