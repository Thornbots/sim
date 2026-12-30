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

// What bench_world itself publishes for each normal_model: none by default, the analytic
// model's on nearly every plate, and roi_depth_node's only where it can resolve the flip.

#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <dji_serial_bridge/msg/panel_detection_array.hpp>

#include "sim/process.hpp"

namespace
{
using dji_serial_bridge::msg::PanelDetectionArray;
constexpr int kDetections = 400;

std::string log_path() {return "/tmp/bench_world_normals_" + std::to_string(getpid()) + ".log";}

// The fraction of detections with a normal, target 3 m ahead turned by yaw (rad).
double fraction_with_normal(const std::string & model, double yaw)
{
  int seen = 0, with_normal = 0;
  auto node = std::make_shared<rclcpp::Node>("bench_world_normals_test");
  auto sub = node->create_subscription<PanelDetectionArray>(
    "cv/panel_detections", 100, [&](PanelDetectionArray::ConstSharedPtr m) {
      for (const auto & d : m->detections) {
        ++seen;
        with_normal += d.has_normal;
        EXPECT_EQ(d.has_normal, d.normal_yaw_std > 0.0);
        EXPECT_EQ(d.has_normal, d.normal.x != 0.0);
      }
    });
  std::vector<std::string> cmd{BENCH_WORLD_EXE, "--ros-args", "-p", "rate:=5.0"};
  if (!model.empty()) {cmd.insert(cmd.end(), {"-p", "normal_model:=" + model});}
  sim::LaunchTree tree(cmd, log_path());
  const auto spin = [&](std::chrono::milliseconds limit, int until) {
      const auto end = std::chrono::steady_clock::now() + limit;
      while (seen < until && std::chrono::steady_clock::now() < end) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    };
  // bench_world takes the yaw only from a running set, as the suite sends it.
  rclcpp::SyncParametersClient parameters(node, "bench_world");
  if (!parameters.wait_for_service(std::chrono::seconds(20)) ||
    !parameters.set_parameters({rclcpp::Parameter("target_yaw", yaw)}).at(0).successful)
  {
    ADD_FAILURE() << "target_yaw was not set: " << tree.read_log();
    return -1.0;
  }
  spin(std::chrono::milliseconds(300), 1 << 30);  // drop detections from before the turn
  seen = with_normal = 0;
  spin(std::chrono::seconds(20), kDetections);
  EXPECT_GE(seen, kDetections) << tree.read_log();
  return seen ? static_cast<double>(with_normal) / seen : -1.0;
}

// The exit status of a bench_world given `model`; 124 if it was still running after 10 s.
int exit_status(const std::string & model)
{
  const std::string cmd = "timeout -k 5 10 " + std::string(BENCH_WORLD_EXE) +
    " --ros-args -p normal_model:=" + model + " > " + log_path() + " 2>&1";
  const int status = std::system(cmd.c_str());
  return WIFEXITED(status) ? WEXITSTATUS(status) : 128;
}
std::string log_text()
{
  std::ifstream in(log_path());
  return {std::istreambuf_iterator<char>(in), {}};
}
}  // namespace

TEST(BenchWorldNormals, TheDefaultSendsNone)
{
  EXPECT_EQ(fraction_with_normal("", 0.0), 0.0);
  EXPECT_EQ(fraction_with_normal("none", M_PI / 4), 0.0);
}

TEST(BenchWorldNormals, AnalyticSendsNearlyEveryOneAt45Degrees)
{
  EXPECT_GT(fraction_with_normal("analytic", M_PI / 4), 0.95);
}

#ifdef SIM_HAVE_PLATE_POSE
TEST(BenchWorldNormals, NodeSendsSomeHeadOnAndAlmostNoneAt45Degrees)
{
  const double head_on = fraction_with_normal("node", 0.0);
  EXPECT_GT(head_on, 0.25);
  EXPECT_LT(head_on, 0.60);
  EXPECT_LT(fraction_with_normal("node", M_PI / 4), 0.05);
}
#endif

TEST(BenchWorldNormals, AnUnknownModelStopsTheBench)
{
  for (const std::string model : {"pipeline", "None"}) {
    const int status = exit_status(model);
    EXPECT_NE(status, 0) << model;
    EXPECT_NE(status, 124) << model << " was accepted";
    EXPECT_NE(log_text().find("normal_model must be"), std::string::npos) << log_text();
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
