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

#include <chrono>
#include <functional>
#include <memory>
#include <optional>

#include <gtest/gtest.h>
#include <rosgraph_msgs/msg/clock.hpp>

#include "../cv/shot_sampler.hpp"

namespace {
constexpr double kTruthPeriod = 1. / 60;

class Sampler : public testing::Test {
protected:
  void SetUp() override {
    rclcpp::InitOptions init;
    init.set_domain_id(87);
    rclcpp::init(0, nullptr, init);
    node_ = std::make_shared<rclcpp::Node>("shot_sampler_test");
    clock_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    truth_ = node_->create_publisher<nav_msgs::msg::Odometry>("/target/ground_truth_odom", 100);
    shooter_ = node_->create_publisher<nav_msgs::msg::Odometry>("/shooter/ground_truth_odom", 100);
    aim_ = node_->create_publisher<geometry_msgs::msg::PointStamped>(sim::mcb_aim::kAimTopic, 100);
    fire_ = node_->create_publisher<geometry_msgs::msg::Vector3Stamped>(
        sim::mcb_aim::kFireTopic, 100);
    tick_ = node_->create_publisher<std_msgs::msg::Header>("/cv/target/tick", 100);
    progress_ = node_->create_subscription<std_msgs::msg::Header>(
        "/bench/progress", 100, [this](const std_msgs::msg::Header &m) {
          progress_s_ = sim::SimTimeNode::stamp_s(m.stamp);
        });
    s_ = std::make_shared<ShotSampler>();
    ASSERT_TRUE(spin_until([&] {
      return clock_->get_subscription_count() && truth_->get_subscription_count() &&
             shooter_->get_subscription_count() && aim_->get_subscription_count() &&
             fire_->get_subscription_count() && tick_->get_subscription_count() &&
             progress_->get_publisher_count();
    }));
  }
  void TearDown() override {
    s_.reset();
    progress_.reset();
    node_.reset();
    rclcpp::shutdown();
  }
  bool spin_until(const std::function<bool()> &done) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done()) {
      if (std::chrono::steady_clock::now() > end)
        return false;
      s_->spin_once_some();
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
  }
  static rclcpp::Time at(double t) { return rclcpp::Time(std::llround(t * 1e9)); }
  void set_clock(double t) {
    rosgraph_msgs::msg::Clock m;
    m.clock = at(t);
    // The sampler's clock has its own thread, so this works without spinning it.
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::abs(s_->now_s() - t) > 1e-6 && std::chrono::steady_clock::now() < end) {
      clock_->publish(m);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_NEAR(s_->now_s(), t, 1e-6);
  }
  void publish_truth(double t) {
    nav_msgs::msg::Odometry m;
    m.header.stamp = at(t);
    m.pose.pose.orientation.w = 1;
    m.pose.pose.position.z = .4;
    shooter_->publish(m);
    m.pose.pose.position.x = 3;
    truth_->publish(m);
  }
  void publish_aim(double t, double y) {
    geometry_msgs::msg::PointStamped m;
    m.header.stamp = at(t);
    m.point.x = 3 - cb::kPanelRadiusX;
    m.point.y = y;
    m.point.z = .4;
    aim_->publish(m);
    std_msgs::msg::Header tick;
    tick.stamp = m.header.stamp;
    tick.frame_id = "odom";
    tick_->publish(tick);
  }
  void publish_fire(double t) {
    geometry_msgs::msg::Vector3Stamped m;
    m.header.stamp = at(t);
    m.vector.x = .02;
    fire_->publish(m);
  }
  bool truth_through(double t) {
    return spin_until([&] {
      return !s_->truth.empty() && !s_->shooter.empty() && s_->truth.back().t > t - 1e-6 &&
             s_->shooter.back().t > t - 1e-6;
    });
  }

  double progress_s_ = -1;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr truth_, shooter_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr aim_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr fire_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr tick_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr progress_;
  std::shared_ptr<ShotSampler> s_;
};
}  // namespace

TEST_F(Sampler, ResetCarriesNothingOver) {
  set_clock(1);
  s_->reset(0);
  s_->score_window(1000, 5000, true);
  publish_aim(1.01, 0);
  publish_fire(1.01);
  publish_truth(1.01);
  ASSERT_TRUE(truth_through(1.01));
  ASSERT_TRUE(spin_until([&] { return s_->fired == 1 && s_->aims.size() == 1; }));

  // The last cell's messages are still queued when the next cell starts.
  publish_truth(1.03);
  publish_aim(1.03, 0);
  publish_fire(1.03);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  set_clock(1.04);
  s_->reset(.1);
  EXPECT_DOUBLE_EQ(s_->stagger, .1);
  EXPECT_FALSE(s_->in_window(1'050'000'000));

  // They count as progress, or the clock would never move again, but not as data.
  ASSERT_TRUE(spin_until([&] { return progress_s_ > 1.03 - 1e-6; }));
  publish_truth(1.05);
  ASSERT_TRUE(truth_through(1.05));
  EXPECT_EQ(s_->truth.size(), 1u);
  EXPECT_EQ(s_->shooter.size(), 1u);
  EXPECT_TRUE(s_->aims.empty());
  EXPECT_EQ(s_->fired, 0);
  EXPECT_EQ(s_->finish(), 0);
}

// Truth is handled before 60 ms of queued aims; the shot must still follow the aim that
// was newest at its exit.
TEST_F(Sampler, LaunchWaitsForTheAimAtExit) {
  set_clock(1);
  s_->reset(0);
  s_->score_window(1000, 5000, false);
  publish_aim(1.01, 1);
  publish_fire(1.05);
  ASSERT_TRUE(spin_until([&] { return s_->fired == 1 && s_->aims.size() == 1; }));
  double t = 1.01;
  for (; t < 1.1; t += kTruthPeriod)
    publish_truth(t);
  ASSERT_TRUE(truth_through(t - kTruthPeriod));

  publish_aim(1.06, 0);
  publish_aim(1.08, 1);
  ASSERT_TRUE(spin_until([&] { return progress_s_ > 1.08 - 1e-6; }));
  for (; t < 1.5; t += kTruthPeriod) {
    publish_truth(t);
    ASSERT_TRUE(truth_through(t));
  }
  ASSERT_TRUE(spin_until([&] { return s_->records.size() == 1; }));
  EXPECT_EQ(s_->hits, 1);
  EXPECT_EQ(s_->lost_truth, 0);
}

TEST_F(Sampler, CountsTruthLostInTheWindow) {
  set_clock(1);
  s_->reset(0);
  s_->score_window(1100, 5000, false);
  publish_truth(1.01);
  publish_truth(1.09);  // before the window
  publish_truth(1.09 + kTruthPeriod);
  publish_truth(1.09 + 4 * kTruthPeriod);
  ASSERT_TRUE(truth_through(1.09 + 4 * kTruthPeriod));
  EXPECT_EQ(s_->lost_truth, 4);  // two of the target's, two of the shooter's
}
