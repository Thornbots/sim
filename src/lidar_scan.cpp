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

#include "sim/keyed_noise.hpp"
#include "sim/lidar_scan.hpp"
#include <cmath>
#include <random>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <utility>

class LidarScan : public rclcpp::Node {
public:
  LidarScan() : Node("lidar_scan") {
    publisher_ = create_publisher<sensor_msgs::msg::LaserScan>(
        "/scan_raw", rclcpp::QoS(10).reliable());
    // Use this instead of gz's noise, which is seeded from the machine and never repeats.
    noise_stddev_m_ = declare_parameter("noise_stddev_m", 0.0);
    seed_ = static_cast<uint64_t>(declare_parameter("seed", 0));
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/sim/scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::UniquePtr scan) {
          add_noise(*scan);
          format_.apply(*scan);
          publisher_->publish(std::move(scan));
        });
  }

private:
  void add_noise(sensor_msgs::msg::LaserScan &scan) const {
    if (noise_stddev_m_ <= 0.0) return;
    const int64_t stamp_ns = static_cast<int64_t>(scan.header.stamp.sec) * 1000000000LL +
                             scan.header.stamp.nanosec;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      auto &range = scan.ranges[i];
      if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) continue;
      std::mt19937_64 rng(sim::noise_key(seed_, 0, stamp_ns, i));
      range += static_cast<float>(std::normal_distribution<double>(0.0, noise_stddev_m_)(rng));
    }
  }

  double noise_stddev_m_ = 0.0;
  uint64_t seed_ = 0;
  sim::LidarScanFormat format_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarScan>());
  rclcpp::shutdown();
  return 0;
}
