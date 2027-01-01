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

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/time.pb.h>
#include <gz/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/header.hpp>

#include "sim/process.hpp"

namespace
{
using namespace std::chrono_literals;

TEST(MatchEnvironmentLockstep, MissingTruthFailsTheRunInsteadOfAPartialTick)
{
  setenv("GZ_PARTITION", ("match_env_" + std::to_string(getpid())).c_str(), 1);
  const std::string log = "/tmp/match_env_" + std::to_string(getpid()) + ".log";
  auto node = std::make_shared<rclcpp::Node>("match_environment_lockstep_test");
  auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  auto odom = node->create_publisher<nav_msgs::msg::Odometry>("/sim/raw_odom", 10);
  bool ready = false;
  auto ready_sub = node->create_subscription<std_msgs::msg::Header>(
    "/match_environment/ready", rclcpp::QoS(1).reliable().transient_local(),
    [&](std_msgs::msg::Header::ConstSharedPtr) {ready = true;});
  std::set<int> paths;  // ms
  auto path_sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "/sim/match/opponent_0/path", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      paths.insert(static_cast<int>(m->header.stamp.nanosec / 1000000));
    });
  gz::transport::Node gz;
  std::atomic<int> timeouts{0};
  gz.Subscribe<gz::msgs::Time>(
    "/sim/lockstep/timeout", [&](const gz::msgs::Time &) {++timeouts;});
  const std::vector<std::string> robots{"sentry", "opponent_0", "ally_0", "opponent_1"};
  std::map<std::string, gz::transport::Node::Publisher> truth;
  for (const auto & name : robots) {
    truth[name] = gz.Advertise<gz::msgs::Pose_V>("/model/" + name + "/pose");
  }
  sim::LaunchTree tree({MATCH_ENVIRONMENT_EXE, "--ros-args", "-p", "stage:=mcb_match", "-p",
      "deterministic_epoch_zero:=true", "-p", "use_sim_time:=true", "-p", "max_wait_s:=2.0"}, log);
  const auto wait = [&](const std::function<bool()> & done, std::chrono::duration<double> limit) {
      const auto end = std::chrono::steady_clock::now() + limit;
      while (std::chrono::steady_clock::now() < end) {
        rclcpp::spin_some(node);
        if (done()) {return true;}
        std::this_thread::sleep_for(2ms);
      }
      return done();
    };
  const auto publish = [&](int ms, bool with_ally) {
      for (const auto & name : robots) {
        if (name == "ally_0" && !with_ally) {continue;}
        gz::msgs::Pose_V msg;
        for (const auto & part : {name, name + "::root"}) {
          auto * pose = msg.add_pose();
          pose->set_name(part);
          pose->mutable_orientation()->set_w(1.0);
          pose->mutable_header()->mutable_stamp()->set_nsec(ms * 1000000);
        }
        truth[name].Publish(msg);
      }
      nav_msgs::msg::Odometry sample;
      sample.header.stamp.nanosec = ms * 1000000;
      sample.pose.pose.orientation.w = 1.0;
      odom->publish(sample);
      rosgraph_msgs::msg::Clock now;
      now.clock.nanosec = ms * 1000000;
      clock->publish(now);
    };
  ASSERT_TRUE(wait([&] {
      if (!ready) {publish(0, true);}
      return ready && path_sub->get_publisher_count() > 0 && truth["ally_0"].HasConnections();
    }, 20s)) << tree.read_log();
  for (int ms = 10; ms <= 50; ms += 10) {
    ASSERT_TRUE(wait([&] {publish(ms, true); return paths.count(ms) > 0;}, 5s))
      << ms << " ms\n" << tree.read_log();
  }
  publish(60, false);
  EXPECT_TRUE(wait([&] {return timeouts > 0;}, 10s)) << tree.read_log();
  for (int ms = 70; ms <= 90; ms += 10) {
    publish(ms, true);
    wait([] {return false;}, 100ms);
  }
  EXPECT_EQ(*paths.rbegin(), 50);
  EXPECT_NE(tree.read_log().find("lockstep timeout: match environment"), std::string::npos)
    << tree.read_log();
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
