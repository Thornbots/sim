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

// pose_emulator's ~/trigger_jerk against a stand-in for gz's world services.

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <dji_serial_bridge/msg/robot_pose.hpp>
#include <gtest/gtest.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "sim/field.hpp"
#include "sim/jerk_offset.hpp"
#include "sim/process.hpp"

namespace {
using namespace std::chrono_literals;

TEST(JerkOffset, StartsAtTheFirstSampleAtTheDestination) {
  sim::JerkOffset offset;
  offset.start(1.0, 2.0, 0.2, -0.1);
  EXPECT_FALSE(offset.landed(10'000'000, 1.00, 2.0));
  EXPECT_FALSE(offset.landed(20'000'000, 1.03, 2.0));  // still driving, 3 m/s
  EXPECT_TRUE(offset.landed(30'000'000, 1.23, 1.9));
  EXPECT_FALSE(offset.pending());
  EXPECT_FALSE(offset.landed(40'000'000, 1.26, 1.9));
}

TEST(JerkOffset, AJerkHiddenByMotionStillSettles) {
  sim::JerkOffset offset;
  offset.start(0.0, 0.0, -0.001, 0.0);
  int landed = 0;
  for (int i = 1; i <= 200; ++i) landed += offset.landed(i * 10'000'000LL, 0.04 * i, 0.0);
  EXPECT_EQ(landed, 1);
}

class PoseEmulatorJerk : public testing::Test {
protected:
  void SetUp() override {
    setenv("GZ_PARTITION", ("jerk_" + std::to_string(getpid())).c_str(), 1);
    node_ = std::make_shared<rclcpp::Node>("pose_emulator_jerk_test");
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/sim/raw_odom", 10);
    pose_ = node_->create_subscription<dji_serial_bridge::msg::RobotPose>(
        "/dji_serial_bridge/pose", 100,
        [this](dji_serial_bridge::msg::RobotPose::ConstSharedPtr m) {
          poses_.push_back({m->x, m->y});
        });
    jerk_ = node_->create_client<std_srvs::srv::Trigger>("/pose_emulator/trigger_jerk");
    gz_ = std::make_unique<gz::transport::Node>();
    std::function<bool(const gz::msgs::WorldControl &, gz::msgs::Boolean &)> control =
        [](const gz::msgs::WorldControl &, gz::msgs::Boolean &reply) {
          reply.set_data(true);
          return true;
        };
    std::function<bool(const gz::msgs::Pose &, gz::msgs::Boolean &)> set_pose =
        [this](const gz::msgs::Pose &request, gz::msgs::Boolean &reply) {
          if (accept_) {
            // Two more samples from before the teleport, queued while the service runs.
            for (int i = 0; i < 2; ++i) sample();
            x_ = request.position().x();
            y_ = request.position().y();
          }
          reply.set_data(accept_);
          return true;
        };
    ASSERT_TRUE(gz_->Advertise(sim::field::world_path("control"), control));
    ASSERT_TRUE(gz_->Advertise(sim::field::world_path("set_pose"), set_pose));
    tree_ = std::make_unique<sim::LaunchTree>(
        std::vector<std::string>{POSE_EMULATOR_EXE, "--ros-args", "-p", "odom_jerk_stddev:=0.3"},
        "/tmp/pose_emulator_jerk_" + std::to_string(getpid()) + ".log");
    ASSERT_TRUE(wait([this] {return jerk_->service_is_ready() && odom_->get_subscription_count() &&
                                pose_->get_publisher_count();}));
    ASSERT_TRUE(wait([this] {sample(); return !poses_.empty();}));
    settle();
  }
  // Truth moves only when the stand-in teleports the robot.
  void sample() {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = rclcpp::Time((stamp_ms_ += 10) * 1'000'000);
    msg.pose.pose.position.x = x_;
    msg.pose.pose.position.y = y_;
    msg.pose.pose.orientation.w = 1.0;
    odom_->publish(msg);
  }
  bool wait(const std::function<bool()> &done, std::chrono::duration<double> limit = 15s) {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node_);
      if (done()) return true;
      std::this_thread::sleep_for(5ms);
    }
    return done();
  }
  void settle() { wait([] {return false;}, 200ms); }
  std_srvs::srv::Trigger::Response::SharedPtr trigger() {
    poses_.clear();
    auto reply = jerk_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if (!wait([&] {return reply.wait_for(0s) == std::future_status::ready;})) return nullptr;
    const auto response = reply.get();
    for (int i = 0; i < 5; ++i) {
      sample();
      settle();
    }
    return response;
  }
  void expect_no_jump(size_t samples) {
    EXPECT_EQ(poses_.size(), samples);
    for (const auto &pose : poses_) {
      EXPECT_NEAR(std::hypot(pose[0], pose[1]), 0.0, 1e-6);
    }
  }

  double x_ = 5.25, y_ = -3.0;
  int64_t stamp_ms_ = 0;
  std::atomic<bool> accept_{true};
  std::vector<std::array<double, 2>> poses_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<dji_serial_bridge::msg::RobotPose>::SharedPtr pose_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr jerk_;
  std::unique_ptr<gz::transport::Node> gz_;
  std::unique_ptr<sim::LaunchTree> tree_;
};

TEST_F(PoseEmulatorJerk, ARefusedTeleportFailsAndLeavesOdometryAlone) {
  accept_ = false;
  const auto response = trigger();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message.find("dx="), std::string::npos) << response->message;
  expect_no_jump(5);
}

TEST_F(PoseEmulatorJerk, SamplesQueuedFromBeforeTheTeleportDoNotJump) {
  for (int i = 0; i < 2; ++i) {
    const double before = x_;
    const auto response = trigger();
    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
    EXPECT_NE(x_, before);
    expect_no_jump(7);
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
