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

// The lidar stamps lockstep expects, for both gz-sensors roundings, and scan_odom_gate on them.

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <gtest/gtest.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/header.hpp>

#include "sim/process.hpp"
#include "sim/scan_schedule.hpp"

namespace
{
using namespace std::chrono_literals;
constexpr int64_t kMs = 1000000;
constexpr int64_t kPeriod = 89285714;  // 1 / 11.2 Hz
constexpr int64_t kStart = 170 * kMs, kLag = 30 * kMs, kHoldPeriod = 34 * kMs;

// Graded scans (from the second) as gz-sensors-vendor 0.0.6 stamps them: 89 ms steps.
std::vector<int64_t> truncated(int count)
{
  std::vector<int64_t> stamps;
  for (int i = 0; i < count; ++i) {stamps.push_back((179 + 89LL * i) * kMs);}
  return stamps;
}

// And 0.0.8: each multiple of the true period, on the first step at or after it.
std::vector<int64_t> exact(int count)
{
  std::vector<int64_t> stamps;
  for (int i = 0; i < count; ++i) {stamps.push_back(((i + 2) * kPeriod + kMs - 1) / kMs * kMs);}
  return stamps;
}

sim::ScanSchedule schedule() {return {kPeriod, kStart, kMs};}

TEST(ScanSchedule, TheSequencesAreTheOnesGzPublishes)
{
  EXPECT_EQ(truncated(3), (std::vector<int64_t>{179 * kMs, 268 * kMs, 357 * kMs}));
  EXPECT_EQ(exact(3), (std::vector<int64_t>{179 * kMs, 268 * kMs, 358 * kMs}));
}

// Ten minutes of scans: no drift, and every scan leaves at the first hold a lag after it.
TEST(ScanSchedule, EveryScanIsReleasedAtTheFirstHoldALagAfterItsStamp)
{
  for (const auto & stamps : {truncated(6700), exact(6700)}) {
    auto expected = schedule();
    std::map<int64_t, bool> answers;
    size_t published = 0, released = 0;
    for (int64_t hold = 102 * kMs; hold < stamps.back(); hold += kHoldPeriod) {
      while (published < stamps.size() && stamps[published] <= hold) {
        answers[stamps[published++]] = true;
      }
      const auto due = expected.take_due(answers, hold, kLag);
      ASSERT_TRUE(due) << "stalled at " << hold;
      for (const auto & [stamp, increment] : *due) {
        ASSERT_EQ(stamp, stamps[released++]);
        ASSERT_LE(stamp + kLag, hold);
        ASSERT_GT(stamp + kLag, hold - kHoldPeriod);
        answers.erase(stamp);
      }
    }
    EXPECT_GE(released + 2, stamps.size());
  }
}

TEST(ScanSchedule, AnUnansweredScanWaitsAndALostOneThrows)
{
  for (const auto & stamps : {truncated(400), exact(400)}) {
    for (size_t lost = 1; lost + 1 < stamps.size(); ++lost) {
      auto expected = schedule();
      for (size_t i = 0; i < lost; ++i) {expected.accept(stamps[i]);}
      std::map<int64_t, bool> answers;
      const int64_t hold = stamps[lost] + kLag;
      EXPECT_FALSE(expected.take_due(answers, hold, kLag));
      EXPECT_FALSE(expected.take_due(answers, hold, kLag)) << "waiting changed the schedule";
      answers[stamps[lost + 1]] = true;
      EXPECT_THROW(expected.take_due(answers, hold, kLag), std::runtime_error);
      EXPECT_THROW(expected.accept(stamps[lost + 1]), std::runtime_error);
      EXPECT_NO_THROW(expected.accept(stamps[lost]));
    }
  }
}

// The 90, 178 ms phase of a lidar gz created before it had a subscriber.
TEST(ScanSchedule, AScanAStepBeforeItsWindowIsTooEarly)
{
  auto expected = schedule();
  EXPECT_FALSE(expected.too_early(90 * kMs));  // the scan before kStart
  EXPECT_TRUE(expected.too_early(178 * kMs));
  EXPECT_THROW(expected.accept(178 * kMs), std::runtime_error);
  EXPECT_FALSE(expected.too_early(179 * kMs));
  expected.accept(179 * kMs);
  EXPECT_FALSE(expected.too_early(179 * kMs));
  EXPECT_TRUE(expected.too_early(267 * kMs));
  EXPECT_FALSE(expected.too_early(268 * kMs));
}

TEST(ScanSchedule, AnExtraScanThrows)
{
  auto expected = schedule();
  expected.accept(179 * kMs);
  EXPECT_THROW(expected.accept(179 * kMs), std::runtime_error);
  EXPECT_THROW(expected.accept(267 * kMs), std::runtime_error);
  EXPECT_THROW(expected.accept(270 * kMs), std::runtime_error);
}

// A scan that may still be due at a hold but is stamped a step later waits for the next one.
TEST(ScanSchedule, AScanOneStepShortOfTheLagIsKept)
{
  auto expected = schedule();
  expected.accept(179 * kMs);
  std::map<int64_t, bool> answers{{269 * kMs, true}};
  const auto early = expected.take_due(answers, 298 * kMs, kLag);
  ASSERT_TRUE(early);
  EXPECT_TRUE(early->empty());
  EXPECT_EQ(expected.take_due(answers, 299 * kMs, kLag)->size(), 1u);
}

TEST(ScanSchedule, APeriodUnderAStepIsRefused)
{
  EXPECT_THROW(sim::ScanSchedule(kMs / 2, 0, kMs), std::invalid_argument);
  EXPECT_THROW(sim::ScanSchedule(0, 0, kMs), std::invalid_argument);
}

// Drives the node: the test is the clock, rf2o and the navigation adapter.
class Gate : public testing::Test
{
protected:
  void run(const std::vector<int64_t> & scans, int64_t end_ns)
  {
    node_ = std::make_shared<rclcpp::Node>("scan_schedule_test");
    clock_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/scan_odom", 100);
    quality_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/scan_odom/quality", 100);
    forward_ = node_->create_publisher<nav_msgs::msg::Odometry>("/localization/scan_odom", 100);
    gated_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/scan_odom/gated", 100, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        released_[rclcpp::Time(m->header.stamp).nanoseconds()] = hold_;
        forward_->publish(*m);
      });
    mark_ = node_->create_subscription<std_msgs::msg::Header>(
      "/sim/e2e/scan_released", 100, [this](std_msgs::msg::Header::ConstSharedPtr m) {
        marked_ = rclcpp::Time(m->stamp).nanoseconds();
      });
    const std::string log = "/tmp/scan_odom_gate_" + std::to_string(getpid()) + ".log";
    tree_ = std::make_unique<sim::LaunchTree>(
      std::vector<std::string>{SCAN_ODOM_GATE_EXE, "--ros-args",
        "-p", "scan_period_s:=" + std::to_string(kPeriod * 1e-9)}, log);
    ASSERT_TRUE(wait([&] {
        return odom_->get_subscription_count() > 0 && quality_->get_subscription_count() > 0 &&
               forward_->get_subscription_count() > 0 && clock_->get_subscription_count() > 0 &&
               gated_->get_publisher_count() > 0 && mark_->get_publisher_count() > 0;
      }, 20s)) << tree_->read_log();
    size_t next = 0;
    for (hold_ = 102 * kMs; hold_ < end_ns; hold_ += kHoldPeriod) {
      for (; next < scans.size() && scans[next] <= hold_; ++next) {answer(scans[next]);}
      // The node may match our subscriptions after we match it, which loses its first marks. No
      // scan is due at those holds, and gated_ was announced before mark_, so a mark proves both.
      const bool warming_up = marked_ < 0 && hold_ < scans.front() + kLag;
      if (!wait([&] {return marked_ == hold_;}, 3s) && !warming_up) {return;}
    }
  }

  void answer(int64_t stamp)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = rclcpp::Time(stamp);
    odom_->publish(odom);
    diagnostic_msgs::msg::DiagnosticArray quality;
    quality.header.stamp = odom.header.stamp;
    quality.status.resize(1);
    quality.status[0].values.resize(1);
    quality.status[0].values[0].key = "increment";
    quality.status[0].values[0].value = "full";
    quality_->publish(quality);
  }

  bool wait(const std::function<bool()> & done, std::chrono::duration<double> limit)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done() && tree_->alive() && std::chrono::steady_clock::now() < end) {
      rosgraph_msgs::msg::Clock now;
      now.clock = rclcpp::Time(hold_);
      clock_->publish(now);
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(1ms);
    }
    return done();
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_, forward_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr quality_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gated_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr mark_;
  std::unique_ptr<sim::LaunchTree> tree_;
  std::map<int64_t, int64_t> released_;  // scan stamp to the hold it left at
  int64_t hold_ = kMs, marked_ = -1;
};

TEST_F(Gate, ReleasesEveryScanOfEitherSequence)
{
  for (const auto & scans : {truncated(40), exact(40)}) {
    released_.clear();
    hold_ = kMs;
    marked_ = -1;
    run(scans, scans.back() + 70 * kMs);
    ASSERT_EQ(released_.size(), scans.size()) << tree_->read_log();
    for (const auto & [stamp, hold] : released_) {
      EXPECT_GE(hold, stamp + kLag);
      EXPECT_LT(hold, stamp + kLag + kHoldPeriod);
    }
    tree_->stop();
  }
}

TEST_F(Gate, ALostScanEndsTheNode)
{
  auto scans = exact(10);
  const int64_t lost = scans[4];
  scans.erase(scans.begin() + 4);
  run(scans, scans.back());
  EXPECT_EQ(released_.size(), 4u);
  EXPECT_LT(marked_, lost + kLag);  // the hold that needs it never passes
  answer(scans[4]);
  EXPECT_FALSE(wait([] {return false;}, 5s));
  EXPECT_FALSE(tree_->alive()) << tree_->read_log();
  EXPECT_NE(tree_->read_log().find("a scan was lost"), std::string::npos) << tree_->read_log();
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
