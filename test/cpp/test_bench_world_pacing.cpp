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

// The scorer's handoff at a fixed real_time_factor: bench_world holds while /bench/pacing
// is off and resumes at the rate. Lockstep and fixed rates share the scorer.

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <unistd.h>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "sim/process.hpp"

namespace
{
using namespace std::chrono_literals;
using Wall = std::chrono::steady_clock;

class BenchWorldPacing : public testing::Test
{
protected:
  BenchWorldPacing()
  : log_("/tmp/bench_world_pacing_" + std::to_string(getpid()) + ".log"),
    node_(std::make_shared<rclcpp::Node>("bench_world_pacing_test"))
  {
    progress_ = node_->create_publisher<std_msgs::msg::Header>(
      "/bench/progress", rclcpp::QoS(100).reliable());
    clock_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", 10, [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
        sim_ = rclcpp::Time(m->clock).seconds();
      });
    paused_ = node_->create_subscription<std_msgs::msg::Header>(
      "/bench/paused", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Header::ConstSharedPtr m) {
        paused_at_ = rclcpp::Time(m->stamp).seconds();
      });
    pacing_ = node_->create_client<std_srvs::srv::SetBool>("/bench/pacing");
  }

  bool wait(const std::function<bool()> & done, std::chrono::duration<double> limit)
  {
    const auto end = Wall::now() + limit;
    while (!done() && Wall::now() < end) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(1ms);
    }
    return done();
  }

  void run_for(std::chrono::duration<double> wall) {wait([] {return false;}, wall);}

  bool set_pacing(bool on)
  {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = on;
    auto future = pacing_->async_send_request(request);
    return wait([&] {return future.wait_for(0s) == std::future_status::ready;}, 10s) &&
           future.get()->success;
  }

  // Report what the scorer last saw, as it does with each truth sample.
  void send_progress()
  {
    std_msgs::msg::Header h;
    h.stamp = rclcpp::Time(static_cast<int64_t>(sim_ * 1e9));
    progress_->publish(h);
  }

  std::string log_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr progress_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr paused_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr pacing_;
  double sim_ = 0.0;
  std::optional<double> paused_at_;
};

TEST_F(BenchWorldPacing, FixedRateHoldsBetweenCasesAndResumesAtTheRate)
{
  sim::LaunchTree tree({BENCH_WORLD_EXE, "--ros-args", "-p", "rate:=1.0",
      "-p", "start_paused:=true"}, log_);
  ASSERT_TRUE(wait([&] {
      return pacing_->service_is_ready() && progress_->get_subscription_count() > 0 &&
             clock_->get_publisher_count() > 0;
    }, 20s)) << tree.read_log();
  ASSERT_TRUE(wait([&] {return paused_at_.has_value();}, 5s))
    << "start_paused did not hold: /clock is at " << sim_ << " s";
  EXPECT_EQ(*paused_at_, 0.0);
  run_for(1s);
  EXPECT_EQ(sim_, 0.0) << "/clock ran while start_paused";

  // First case: real time from the hold, not a sprint through the time held.
  ASSERT_TRUE(set_pacing(true));
  auto wall = Wall::now();
  ASSERT_TRUE(wait([&] {return sim_ >= 1.0;}, 20s)) << "/clock did not start";
  EXPECT_GT(std::chrono::duration<double>(Wall::now() - wall).count(), 0.8);

  // Between cases: the hold reports the scorer's last progress.
  const double last = sim_;
  send_progress();
  ASSERT_TRUE(set_pacing(false));
  ASSERT_TRUE(wait([&] {return *paused_at_ >= last - 1e-6;}, 5s))
    << "/bench/pacing off did not hold: /clock is at " << sim_ << " s";
  run_for(200ms);
  const double held = sim_;
  run_for(1s);
  EXPECT_EQ(sim_, held) << "/clock ran while paused";

  // Second case: again real time from the hold.
  ASSERT_TRUE(set_pacing(true));
  wall = Wall::now();
  ASSERT_TRUE(wait([&] {return sim_ >= held + 1.0;}, 20s)) << "/clock did not resume";
  EXPECT_GT(std::chrono::duration<double>(Wall::now() - wall).count(), 0.8);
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
