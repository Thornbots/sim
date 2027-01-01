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

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include "sim/cv_head_aim_core.hpp"
#include "sim/process.hpp"

namespace
{
using namespace std::chrono_literals;
namespace core = sim::cv_head_aim;

class HeadPitchLimits : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    setenv("GZ_PARTITION", ("pitch_limits_" + std::to_string(getpid())).c_str(), 1);
    setenv("GZ_SIM_RESOURCE_PATH", SIM_SOURCE_DIR "/..", 1);
  }

  void SetUp() override
  {
    base_ = testing::TempDir() + "pitch_limits_" + std::to_string(getpid());
    std::ofstream(base_ + ".urdf") << sim::capture(
      {"xacro", SIM_SOURCE_DIR "/urdf/sentry_v2.urdf.xacro"}, 60.0);
    const std::string sdf = sim::capture({"gz", "sdf", "-p", base_ + ".urdf"}, 60.0);
    const auto begin = sdf.find("<model"), end = sdf.rfind("</model>");
    ASSERT_NE(begin, std::string::npos) << sdf;
    ASSERT_NE(end, std::string::npos);
    std::ofstream(base_ + ".sdf") <<
      "<sdf version='1.9'><world name='pitch_limits'><gravity>0 0 0</gravity>"
      "<physics type='ode'><max_step_size>0.001</max_step_size>"
      "<real_time_factor>1</real_time_factor></physics>"
      "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>" <<
      sdf.substr(begin, end - begin) <<
      "<joint name='hold' type='fixed'><parent>world</parent><child>root</child></joint>"
      "</model></world></sdf>";

    gz_ = std::make_unique<gz::transport::Node>();
    command_ = gz_->Advertise<gz::msgs::Double>("/model/sentry/joint/headpitch/cmd_pos");
    gz_->Subscribe<gz::msgs::Pose_V>(
      "/model/sentry/pose", [this](const gz::msgs::Pose_V & msg) {
        for (const auto & pose : msg.pose()) {
          const auto & name = pose.name();
          if (name != "head_pitch" && name != "sentry::head_pitch") {continue;}
          const auto & p = pose.position();
          const auto & q = pose.orientation();
          std::lock_guard<std::mutex> lock(mutex_);
          head_ = Eigen::Translation3d(p.x(), p.y(), p.z()) *
            Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z());
        }
      });
    server_ = std::make_unique<sim::LaunchTree>(
      std::vector<std::string>{SIM_GZ_SERVER, base_ + ".sdf", "-r"}, base_ + ".log");
  }

  void TearDown() override
  {
    if (server_) {server_->stop();}
    for (const auto * suffix : {".urdf", ".sdf", ".log"}) {
      std::filesystem::remove(base_ + suffix);
    }
  }

  // m, how far the muzzle settles above the pitch axis.
  std::optional<double> muzzle_rise(double command)
  {
    gz::msgs::Double msg;
    msg.set_data(command);
    std::optional<double> last;
    int still = 0;
    for (int i = 0; i < 300 && still < 10; ++i) {
      command_.Publish(msg);
      std::this_thread::sleep_for(100ms);
      std::lock_guard<std::mutex> lock(mutex_);
      if (!head_) {continue;}
      const double rise = (head_->linear() * Eigen::Vector3d(
          core::kMuzzlelinkOriginX, core::kMuzzlelinkOriginY, core::kMuzzlelinkOriginZ)).z();
      still = last && std::abs(rise - *last) < 1e-5 && std::abs(rise) > 1e-3 ? still + 1 : 0;
      last = rise;
    }
    return still == 10 ? last : std::nullopt;
  }

  std::string base_;
  std::unique_ptr<gz::transport::Node> gz_;
  gz::transport::Node::Publisher command_;
  std::mutex mutex_;
  std::optional<Eigen::Isometry3d> head_;
  std::unique_ptr<sim::LaunchTree> server_;
};

TEST_F(HeadPitchLimits, StopsAt20DegreesDownAnd5DegreesUp)
{
  const double degree = M_PI / 180;
  const auto down = muzzle_rise(1.0);
  ASSERT_TRUE(down) << server_->read_log();
  EXPECT_NEAR(std::asin(*down / core::kMuzzlelinkOriginX), -20 * degree, 0.2 * degree);
  const auto up = muzzle_rise(-1.0);
  ASSERT_TRUE(up) << server_->read_log();
  EXPECT_NEAR(std::asin(*up / core::kMuzzlelinkOriginX), 5 * degree, 0.2 * degree);
}
}  // namespace
