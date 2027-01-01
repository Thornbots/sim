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

#include "mcb_aim_fixture.hpp"
#include "dji_serial_bridge/msg/cv_target.hpp"
#include "dji_serial_bridge/msg/ref_sys_status.hpp"
#include "dji_serial_bridge/msg/robot_pose.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sim/mcb_firmware.hpp"
#include "sim/process.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <gtest/gtest.h>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
TEST(McbBridgePty, NativeMcbThroughRealRosBridge) {
  const char *path = std::getenv("MCB_FIRMWARE_BINARY");
  const std::string binary =
      path ? path
           : (std::filesystem::path(SIM_SOURCE_DIR).parent_path() /
              "firmware/MCBV3/MCB-project/build/sim/scons-release/"
              "MCB-project.elf")
                 .string();
  if (access(binary.c_str(), X_OK) != 0) {
    GTEST_SKIP() << "needs ROS and the compiled MCB firmware";
  }
  const auto directory =
      std::filesystem::path("/tmp/mcb_bridge_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  sim::mcb_firmware::PtyLink link((directory / "mcb").string());
  sim::mcb_firmware::Firmware firmware(link.master(), binary, "stop", true);
  sim::mcb_firmware::Referee ref;
  sim::mcb_aim_fixture::prepare_alignment(firmware, ref);
  const auto aligned = sim::mcb_aim_fixture::aligned_readings(-3, 1, .2);
  rclcpp::InitOptions init;
  init.set_domain_id(87);
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr, init);
  struct ContextGuard {
    std::shared_ptr<rclcpp::Context> ctx;
    ~ContextGuard() { ctx->shutdown("native MCB test finished"); }
  } context_guard{context};
  auto node = std::make_shared<rclcpp::Node>(
      "native_mcb_test", rclcpp::NodeOptions().context(context));
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  std::vector<dji_serial_bridge::msg::RobotPose> poses;
  std::vector<dji_serial_bridge::msg::RefSysStatus> refs;
  const auto pose_sub =
      node->create_subscription<dji_serial_bridge::msg::RobotPose>(
          "/dji_serial_bridge/pose", rclcpp::SensorDataQoS(),
          [&](dji_serial_bridge::msg::RobotPose::ConstSharedPtr msg) {
            poses.push_back(*msg);
          });
  const auto ref_sub =
      node->create_subscription<dji_serial_bridge::msg::RefSysStatus>(
          "/dji_serial_bridge/ref_sys", rclcpp::SensorDataQoS(),
          [&](dji_serial_bridge::msg::RefSysStatus::ConstSharedPtr msg) {
            refs.push_back(*msg);
          });
  const auto cv = node->create_publisher<dji_serial_bridge::msg::TargetState>(
      "/dji_serial_bridge/target_state", rclcpp::SensorDataQoS());
  const auto reloc = node->create_publisher<geometry_msgs::msg::PointStamped>(
      "/dji_serial_bridge/relocalize", 10);
  sim::LaunchTree bridge("bridge",
                         {"env", "ROS_DOMAIN_ID=87", "ros2", "run",
                          "dji_serial_bridge", "dji_serial_bridge_node",
                          "--ros-args", "-p", "device:=" + link.link(), "-p",
                          "debug_log:=false", "-p", "read_poll_ms:=2"},
                         (directory / "bridge.log").string());
  std::atomic<bool> stop{false};
  std::atomic<size_t> shots{0};
  std::mutex mutex;
  std::string error;
  std::thread thread([&] {
    try {
      while (!stop) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if (!stop) {
          shots += firmware.step(5, aligned, ref).shots.size();
        }
      }
    } catch (const std::exception &e) {
      std::lock_guard<std::mutex> lock(mutex);
      error = e.what();
    }
  });
  struct ThreadGuard {
    std::atomic<bool> &stop;
    std::thread &thread;
    ~ThreadGuard() {
      stop = true;
      if (thread.joinable()) {
        thread.join();
      }
    }
  } thread_guard{stop, thread};
  const auto wait = [&](const std::function<bool()> &predicate,
                        const std::function<void()> &publish = {}) {
    const auto end =
        std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (!predicate() && std::chrono::steady_clock::now() < end) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!error.empty()) {
          ADD_FAILURE() << error;
          return false;
        }
      }
      if (!bridge.alive()) {
        ADD_FAILURE() << bridge.read_log();
        return false;
      }
      if (publish) {
        publish();
      }
      executor.spin_once(std::chrono::milliseconds(30));
    }
    if (!predicate()) {
      ADD_FAILURE() << bridge.read_log();
      return false;
    }
    return true;
  };
  ASSERT_TRUE(wait([&] { return !poses.empty() && !refs.empty(); }));
  EXPECT_NEAR(poses.back().x, 0.0, 1e-6);
  EXPECT_NEAR(poses.back().y, 0.0, 1e-6);
  EXPECT_EQ(poses.back().header.frame_id, "odom");
  EXPECT_TRUE(refs.back().is_on_blue_team);
  EXPECT_EQ(refs.back().robot_id, 7);
  dji_serial_bridge::msg::TargetState target;
  target.center.x = -3;
  target.center.y = 1.0;
  target.center.z = 0.2;
  target.yaw = 0.0;
  target.radius = {0.25F, 0.25F};
  target.confidence = 1.0;
  target.robot_track_id = 1;
  target.valid = true;
  auto next_cv = std::chrono::steady_clock::time_point::min();
  ASSERT_TRUE(wait([&] { return shots >= 3; },
                   [&] {
                     if (std::chrono::steady_clock::now() >= next_cv) {
                       target.header.stamp = node->now();
                       target.detection_stamp = target.header.stamp;
                       cv->publish(target);
                       next_cv = std::chrono::steady_clock::now() +
                                 std::chrono::milliseconds(100);
                     }
                   }));
  geometry_msgs::msg::PointStamped point;
  point.point.x = 1.25;
  point.point.y = -0.75;
  point.header.frame_id = "nav_odom";
  const auto pose_count = poses.size();
  EXPECT_TRUE(wait(
      [&] { return poses.size() >= pose_count + 20; },
      [&] { reloc->publish(point); }));
  EXPECT_NEAR(poses.back().x, 0.0, 1e-6);
  EXPECT_NEAR(poses.back().y, 0.0, 1e-6);
  EXPECT_NE(bridge.read_log().find("navigation fix:"), std::string::npos);
}

TEST(McbBridgePty, PacksTheIdleLookPointAndItsTwoPermissionBitsThroughTheRealBridge) {
  namespace wire = sim::mcb_protocol;
  const auto directory = std::filesystem::path("/tmp/mcb_flags_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  sim::mcb_firmware::PtyLink link((directory / "mcb").string());
  fcntl(link.master(), F_SETFL, fcntl(link.master(), F_GETFL) | O_NONBLOCK);
  rclcpp::InitOptions init;
  init.set_domain_id(87);
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr, init);
  struct ContextGuard {
    std::shared_ptr<rclcpp::Context> ctx;
    ~ContextGuard() { ctx->shutdown("bridge flags test finished"); }
  } guard{context};
  auto node = std::make_shared<rclcpp::Node>("bridge_flags_test", rclcpp::NodeOptions().context(context));
  auto cv = node->create_publisher<dji_serial_bridge::msg::CVTarget>(
      "/dji_serial_bridge/cv_target", rclcpp::SensorDataQoS());
  sim::LaunchTree bridge("bridge", {"env", "ROS_DOMAIN_ID=87", "ros2", "run",
      "dji_serial_bridge", "dji_serial_bridge_node", "--ros-args", "-p",
      "device:=" + link.link(), "-p", "debug_log:=false", "-p", "read_poll_ms:=2",
      "-p", "diag_interval_s:=0"},
      (directory / "bridge.log").string());
  wire::DJISerial parser;
  for (uint8_t bits = 0; bits < 4; ++bits) {
    const uint8_t flags = static_cast<uint8_t>(
        ((bits & 1) ? wire::kCvTargetFlagTypeCBasedPatrol : 0) |
        ((bits & 2) ? wire::kCvTargetFlagTurnToHit : 0));
    dji_serial_bridge::msg::CVTarget target;
    target.x = bits + 1.0F;
    target.y = 2;
    target.z = 0.2F;
    target.type_c_based_patrol = flags & wire::kCvTargetFlagTypeCBasedPatrol;
    target.turn_to_hit = flags & wire::kCvTargetFlagTurnToHit;
    bool received = false;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!received && std::chrono::steady_clock::now() < end) {
      ASSERT_TRUE(bridge.alive()) << bridge.read_log();
      target.header.stamp = node->now();
      cv->publish(target);
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      uint8_t data[4096];
      const auto count = read(link.master(), data, sizeof(data));
      if (count <= 0) { continue; }
      for (const auto & frame : parser.feed(data, static_cast<size_t>(count))) {
        if (frame.msg_type != wire::kCvTarget) { continue; }
        ASSERT_EQ(frame.payload.size(), 13U);
        const auto packet = wire::unpack<wire::CvTarget>(frame.payload);
        if (packet.x != target.x) { continue; }
        EXPECT_EQ(packet.flags, flags);
        EXPECT_EQ(packet.y, target.y);
        EXPECT_EQ(packet.z, target.z);
        received = true;
      }
    }
    ASSERT_TRUE(received) << "flags=" << static_cast<int>(flags) << '\n' << bridge.read_log();
  }
  EXPECT_NE(bridge.read_log().find("Diagnostic summary disabled"), std::string::npos);
  EXPECT_EQ(bridge.read_log().find("── DIAG"), std::string::npos);
}

TEST(McbBridgePty, RejectsNegativeDiagnosticIntervalBeforeOpeningTheDevice) {
  const auto log = "/tmp/mcb_negative_diag_" + std::to_string(getpid()) + ".log";
  sim::LaunchTree bridge("bridge", {"env", "ROS_DOMAIN_ID=87", "ros2", "run",
      "dji_serial_bridge", "dji_serial_bridge_node", "--ros-args", "-p",
      "device:=/unused-negative-diag-test", "-p", "diag_interval_s:=-1"}, log);
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (bridge.alive() && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_FALSE(bridge.alive());
  EXPECT_NE(bridge.read_log().find("diag_interval_s must be nonnegative"), std::string::npos);
  EXPECT_EQ(bridge.read_log().find("cannot be stat"), std::string::npos);
}
