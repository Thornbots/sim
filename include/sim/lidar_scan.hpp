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

#ifndef SIM__LIDAR_SCAN_HPP_
#define SIM__LIDAR_SCAN_HPP_

#include <cmath>
#include <limits>
#include <optional>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace sim {
class LidarScanFormat {
public:
  void apply(sensor_msgs::msg::LaserScan &scan) {
    constexpr double period = 1.0 / 11.2;
    const double stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9;
    double duration = period;
    if (previous_stamp_) {
      const double delta = stamp - *previous_stamp_;
      if (delta > 0.5 * period && delta < 1.5 * period)
        duration = delta;
    }
    previous_stamp_ = stamp;
    scan.scan_time = static_cast<float>(duration);
    scan.time_increment = scan.ranges.size() > 1
                              ? scan.scan_time / (scan.ranges.size() - 1)
                              : 0.0f;
    for (auto &range : scan.ranges) {
      if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max)
        range = std::numeric_limits<float>::infinity();
    }
  }

private:
  std::optional<double> previous_stamp_;
};
}
#endif
