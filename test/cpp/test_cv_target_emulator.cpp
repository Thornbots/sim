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
#include <cmath>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <dji_serial_bridge/msg/panel_detection_array.hpp>
#include <gtest/gtest.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "sim/process.hpp"

namespace {
using namespace std::chrono_literals;
constexpr double kSpin = 3.0 * 3.14159265358979323846;  // rad/s

TEST(CvTargetEmulator, WorldHeldHeadOnASpinningChassisSeesAStillTargetStill) {
  auto node = std::make_shared<rclcpp::Node>("cv_target_emulator_test");
  auto root = node->create_publisher<nav_msgs::msg::Odometry>("/sim/raw_odom", 10);
  auto joints = node->create_publisher<sensor_msgs::msg::JointState>("/sim/raw_joint_states", 10);
  auto target = node->create_publisher<nav_msgs::msg::Odometry>("/target/ground_truth_odom", 10);
  std::vector<dji_serial_bridge::msg::PanelDetectionArray> frames;
  auto detections = node->create_subscription<dji_serial_bridge::msg::PanelDetectionArray>(
      "/cv/panel_detections", 100,
      [&](dji_serial_bridge::msg::PanelDetectionArray::ConstSharedPtr m) {frames.push_back(*m);});
  std::vector<std::string> command{CV_TARGET_EMULATOR_EXE, "--ros-args"};
  for (const std::string zero : {"noise_pos_stddev", "noise_depth_range_coeff",
                                 "noise_lateral_rad", "dropout_probability",
                                 "publish_latency_s"}) {
    command.insert(command.end(), {"-p", zero + ":=0.0"});
  }
  const std::string log = "/tmp/cv_target_emulator_" + std::to_string(getpid()) + ".log";
  sim::LaunchTree tree(command, log);
  const auto wait = [&](const std::function<bool()> &done, std::chrono::duration<double> limit) {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node);
      if (done()) return true;
      std::this_thread::sleep_for(1ms);
    }
    return done();
  };
  ASSERT_TRUE(wait([&] {
    return root->get_subscription_count() && joints->get_subscription_count() &&
           target->get_subscription_count() && detections->get_publisher_count();
  }, 15s)) << tree.read_log();
  const auto odometry = [](int ms, double x, double yaw) {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = rclcpp::Time(1'000'000'000LL + ms * 1'000'000LL);
    msg.header.frame_id = "odom";
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.z = 0.3;
    msg.pose.pose.orientation.z = std::sin(yaw / 2);
    msg.pose.pose.orientation.w = std::cos(yaw / 2);
    return msg;
  };
  int next_target = 1;
  for (int ms = 0; ms <= 1000; ms += 10) {
    const double yaw = kSpin * ms * 1e-3;
    while (true) {
      const int at = static_cast<int>(std::ceil(next_target * 1000.0 / 60.0));
      if (at > ms) break;
      target->publish(odometry(at, 3.0, 0.0));
      ++next_target;
    }
    sensor_msgs::msg::JointState joint;
    joint.header.stamp = rclcpp::Time(1'000'000'000LL + ms * 1'000'000LL);
    joint.name = {"headlink", "headpitch"};
    joint.position = {-yaw, 0.0};
    joints->publish(joint);
    if (ms >= 20) root->publish(odometry(ms, 0.0, yaw));
    wait([] {return false;}, 10ms);
  }
  wait([] {return false;}, 200ms);
  ASSERT_GT(frames.size(), 40u) << tree.read_log();
  const auto &first = frames.front();
  ASSERT_FALSE(first.detections.empty());
  for (const auto &frame : frames) {
    ASSERT_EQ(frame.detections.size(), first.detections.size());
    for (size_t i = 0; i < first.detections.size(); ++i) {
      const auto &a = first.detections[i].center, &b = frame.detections[i].center;
      EXPECT_NEAR(std::hypot(a.x - b.x, a.y - b.y, a.z - b.z), 0.0, 1e-4);
    }
  }
}

TEST(CvTargetEmulator, FalseDetectionsArriveWithNoPanelInView) {
  const std::string base = "/tmp/cv_target_emulator_false_" + std::to_string(getpid());
  std::ofstream(base + ".json") << R"({"recall": 1.0, "klass": 1.0, "images": 1, "false": 5,
    "corner_px_mean": 0.5})";
  auto node = std::make_shared<rclcpp::Node>("cv_target_emulator_false_test");
  auto root = node->create_publisher<nav_msgs::msg::Odometry>("/sim/raw_odom", 10);
  auto joints = node->create_publisher<sensor_msgs::msg::JointState>("/sim/raw_joint_states", 10);
  auto target = node->create_publisher<nav_msgs::msg::Odometry>("/target/ground_truth_odom", 10);
  size_t seen = 0;
  auto detections = node->create_subscription<dji_serial_bridge::msg::PanelDetectionArray>(
      "/cv/panel_detections", 100,
      [&](dji_serial_bridge::msg::PanelDetectionArray::ConstSharedPtr m) {
        seen += m->detections.size();
      });
  sim::LaunchTree tree({CV_TARGET_EMULATOR_EXE, "--ros-args", "-p",
                        "detector_stats:=" + base + ".json"}, base + ".log");
  const auto end = std::chrono::steady_clock::now() + 15s;
  for (int ms = 0; seen == 0 && std::chrono::steady_clock::now() < end; ms += 10) {
    const rclcpp::Time stamp(1'000'000'000LL + ms * 1'000'000LL);
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.pose.pose.position.z = 0.3;
    odom.pose.pose.orientation.w = 1.0;
    root->publish(odom);
    odom.pose.pose.position.x = -3.0;  // behind the camera
    target->publish(odom);
    sensor_msgs::msg::JointState joint;
    joint.header.stamp = stamp;
    joint.name = {"headlink", "headpitch"};
    joint.position = {0.0, 0.0};
    joints->publish(joint);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_GT(seen, 0u) << tree.read_log();
}
}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
