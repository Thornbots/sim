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

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <unistd.h>

#include <gtest/gtest.h>
#include <dji_serial_bridge/msg/robot_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/header.hpp>

#include "sim/process.hpp"

namespace
{
using namespace std::chrono_literals;

TEST(PoseConsumedBoot, WaitsUntilTheEkfSpins)
{
  const std::string log = "/tmp/pose_consumed_boot_" + std::to_string(getpid()) + ".log";
  auto node = std::make_shared<rclcpp::Node>("pose_consumed_boot_test");
  auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  auto pose = node->create_publisher<dji_serial_bridge::msg::RobotPose>(
    "/dji_serial_bridge/pose", rclcpp::SensorDataQoS());
  auto odom = node->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  auto input = node->create_publisher<nav_msgs::msg::Odometry>("/localization/ekf_input", 10);
  auto ekf = std::make_shared<rclcpp::Node>("ekf_filter_node");
  auto ekf_out = ekf->create_publisher<nav_msgs::msg::Odometry>("/localization/odom", 10);
  bool ready = false;
  auto ready_sub = node->create_subscription<std_msgs::msg::Header>(
    "/test/boot_ready", rclcpp::QoS(1).reliable().transient_local(),
    [&](std_msgs::msg::Header::ConstSharedPtr) {ready = true;});
  sim::LaunchTree tree({POSE_CONSUMED_EXE, "--ros-args", "-p",
      "boot_ready_topic:=/test/boot_ready"}, log);
  bool ekf_spins = false;
  const auto wait = [&](const std::function<bool()> & done, std::chrono::duration<double> limit) {
      const auto end = std::chrono::steady_clock::now() + limit;
      while (!done() && std::chrono::steady_clock::now() < end) {
        rosgraph_msgs::msg::Clock boot;
        boot.clock.nanosec = 1000000;
        clock->publish(boot);
        rclcpp::spin_some(node);
        if (ekf_spins) {rclcpp::spin_some(ekf);}
        std::this_thread::sleep_for(5ms);
      }
      return done();
    };
  ASSERT_TRUE(wait([&] {
      return ekf_out->get_subscription_count() > 0 && pose->get_subscription_count() > 0 &&
             odom->get_subscription_count() > 0 && input->get_subscription_count() > 0 &&
             ready_sub->get_publisher_count() > 0;
    }, 20s)) << tree.read_log();
  EXPECT_FALSE(wait([&] {return ready;}, 2s)) << "ready before the EKF had its tick timer";
  ekf_spins = true;
  EXPECT_TRUE(wait([&] {return ready;}, 10s)) << tree.read_log();
}
}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
