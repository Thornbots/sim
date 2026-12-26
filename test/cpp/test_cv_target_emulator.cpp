// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// cv_target_emulator without noise: a still target seen from a spinning chassis
// under a world-held head stays put in the camera frame at every sampling phase.

#include <chrono>
#include <cmath>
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
constexpr double kSpin = 3.0 * 3.14159265358979323846;  // rad/s, the match spin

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
  // 100 Hz odometry and joints; the target is 60 Hz on the 1 ms grid, so its
  // stamps fall at many phases between two odometry samples. Odometry starts 20 ms after
  // the joints, as when discovery loses its first samples.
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
  // The camera sits 3 cm off the yaw axis on the head, which does not turn: fixed.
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
}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
