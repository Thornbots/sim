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

#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/header.hpp>

#include "sim/process.hpp"

using std::chrono::milliseconds;

namespace {
constexpr int64_t kPeriodNs = 20'000'000;

class SimClock : public testing::Test {
protected:
  void start(const std::string &max_wait_s, const std::vector<std::string> &extra_args = {}) {
    rclcpp::InitOptions init;
    init.set_domain_id(86);
    rclcpp::init(0, nullptr, init);
    node_ = std::make_shared<rclcpp::Node>("sim_clock_test");
    clock_sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::QoS(1000), [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
          const int64_t t = rclcpp::Time(m->clock).nanoseconds();
          if (!clock_seen_ || t > now_ns_)
            now_ns_ = t;
          clock_seen_ = true;
        });
    stage_ = node_->create_publisher<std_msgs::msg::Header>("/stage", 10);
    log_ = std::filesystem::temp_directory_path() /
           ("sim_clock_test_" + std::to_string(getpid()) + ".log");
    std::vector<std::string> cmd{
        "env", "ROS_DOMAIN_ID=86", SIM_CLOCK_EXE, "--ros-args",
        "-p", "rate:=0.0", "-p", "max_wait_s:=" + max_wait_s,
        "-p", "pace_topics:=['/stage std_msgs/msg/Header 0.020']"};
    cmd.insert(cmd.end(), extra_args.begin(), extra_args.end());
    clock_ = std::make_unique<sim::LaunchTree>("sim_clock", cmd, log_.string());
  }
  void TearDown() override {
    clock_.reset();
    stage_.reset();
    clock_sub_.reset();
    node_.reset();
    rclcpp::shutdown();
    std::filesystem::remove(log_);
  }
  bool spin_until(const std::function<bool()> &done, milliseconds limit) {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done()) {
      if (std::chrono::steady_clock::now() > end)
        return false;
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(milliseconds(1));
    }
    return true;
  }

  bool clock_seen_ = false;
  int64_t now_ns_ = 0;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr stage_;
  std::filesystem::path log_;
  std::unique_ptr<sim::LaunchTree> clock_;
};
}  // namespace

TEST_F(SimClock, WaitsForAllPacingReadyTopics) {
  auto ready_a = rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr{};
  auto ready_b = rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr{};
  start("60.0", {"-p", "pacing_ready_topics:=['/ready_a', '/ready_b']"});
  ready_a = node_->create_publisher<std_msgs::msg::Header>(
      "/ready_a", rclcpp::QoS(1).reliable().transient_local());
  ready_b = node_->create_publisher<std_msgs::msg::Header>(
      "/ready_b", rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(spin_until([&] {
    return clock_seen_ && ready_a->get_subscription_count() > 0 &&
           ready_b->get_subscription_count() > 0;
  }, milliseconds(10000)));
  ready_a->publish(std_msgs::msg::Header{});
  spin_until([] { return false; }, milliseconds(200));
  EXPECT_EQ(now_ns_, 0) << "clock advanced before the second ready topic reported";

  ready_b->publish(std_msgs::msg::Header{});
  EXPECT_TRUE(spin_until([&] { return now_ns_ > kPeriodNs; }, milliseconds(5000)));
}

TEST_F(SimClock, ReEngagesAfterPublisherLeavesAndReturns) {
  start("60.0");
  ASSERT_TRUE(spin_until([&] { return clock_seen_ && stage_->get_subscription_count() > 0; },
                         milliseconds(10000)));
  auto report = [&](int64_t stamp_ns) {
    std_msgs::msg::Header h;
    h.stamp = rclcpp::Time(stamp_ns);
    stage_->publish(h);
  };
  report(now_ns_);
  ASSERT_TRUE(spin_until([&] { return now_ns_ > kPeriodNs; }, milliseconds(5000)));

  // Publisher leaves (between cells); sim_clock must release and advance.
  const int64_t left_at = now_ns_;
  stage_.reset();
  ASSERT_TRUE(spin_until([&] { return now_ns_ > left_at + 10 * kPeriodNs; }, milliseconds(10000)));

  // New publisher arrives with a stamp > 1 period behind sim_ns_; sim_clock must hold.
  stage_ = node_->create_publisher<std_msgs::msg::Header>("/stage", 10);
  ASSERT_TRUE(spin_until([&] { return stage_->get_subscription_count() > 0; }, milliseconds(5000)));
  report(now_ns_ - 5 * kPeriodNs);
  spin_until([] { return false; }, milliseconds(100));
  const int64_t held = now_ns_;
  spin_until([] { return false; }, milliseconds(200));
  EXPECT_EQ(now_ns_, held) << "clock ran on past a re-attached stage that was behind";

  report(held);
  EXPECT_TRUE(spin_until([&] { return now_ns_ >= held + kPeriodNs; }, milliseconds(5000)));
}

TEST_F(SimClock, HandoverHoldsBetweenCellsWithoutRunaway) {
  start("60.0", {"-p", "pacing_ready_topics:=['/bench/ready']", "-p", "handover_wait_s:=1.0"});
  auto ready = node_->create_publisher<std_msgs::msg::Header>(
      "/bench/ready", rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(spin_until([&] {
    return clock_seen_ && ready->get_subscription_count() > 0 && stage_->get_subscription_count() > 0;
  }, milliseconds(10000)));
  ready->publish(std_msgs::msg::Header{});
  ASSERT_TRUE(spin_until([&] { return now_ns_ > 0; }, milliseconds(5000)));

  auto report = [&](int64_t stamp_ns) {
    std_msgs::msg::Header h;
    h.stamp = rclcpp::Time(stamp_ns);
    stage_->publish(h);
  };
  report(now_ns_);
  ASSERT_TRUE(spin_until([&] { return now_ns_ >= 2 * kPeriodNs; }, milliseconds(5000)));

  // Cell 1 ends: both stage_ and ready leave. Clock must hold without running away.
  const int64_t left_at = now_ns_;
  stage_.reset();
  ready.reset();
  spin_until([] { return false; }, milliseconds(150));
  EXPECT_LE(now_ns_, left_at + kPeriodNs) << "clock ran away between cells";

  // Cell 2 arrives and signals /bench/ready: clock advances 1 step and waits for Cell 2.
  stage_ = node_->create_publisher<std_msgs::msg::Header>("/stage", 10);
  ready = node_->create_publisher<std_msgs::msg::Header>(
      "/bench/ready", rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(spin_until([&] {
    return stage_->get_subscription_count() > 0 && ready->get_subscription_count() > 0;
  }, milliseconds(5000)));
  ready->publish(std_msgs::msg::Header{});
  ASSERT_TRUE(spin_until([&] { return now_ns_ > left_at + kPeriodNs; }, milliseconds(5000)));
  const int64_t held = now_ns_;
  spin_until([] { return false; }, milliseconds(150));
  EXPECT_EQ(now_ns_, held) << "clock did not re-hold for Cell 2";
}

TEST_F(SimClock, ReleasesClockAfterHandoverTimeoutWhenScorerDies) {
  start("60.0", {"-p", "pacing_ready_topics:=['/bench/ready']", "-p", "handover_wait_s:=0.3"});
  auto ready = node_->create_publisher<std_msgs::msg::Header>(
      "/bench/ready", rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(spin_until([&] {
    return clock_seen_ && ready->get_subscription_count() > 0 && stage_->get_subscription_count() > 0;
  }, milliseconds(10000)));
  ready->publish(std_msgs::msg::Header{});
  ASSERT_TRUE(spin_until([&] { return now_ns_ > 0; }, milliseconds(5000)));

  std_msgs::msg::Header h;
  h.stamp = rclcpp::Time(now_ns_);
  stage_->publish(h);
  ASSERT_TRUE(spin_until([&] { return now_ns_ >= 2 * kPeriodNs; }, milliseconds(5000)));

  // Scorer dies or last cell ends: clock releases after handover_wait_s with a warning.
  const int64_t died_at = now_ns_;
  stage_.reset();
  ready.reset();
  EXPECT_TRUE(spin_until([&] { return now_ns_ > died_at + 5 * kPeriodNs; }, milliseconds(5000)));
  EXPECT_NE(clock_->log_text().find("publisher gone for 0.3 s"), std::string::npos);
}
