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

// Base tilt end to end: the hosted sentry firmware in Gazebo holds the pitch joint
// while the chassis pitches under it, and still reports the barrel's world pitch
// in POSE (README.md#chicken-mode-check).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <unistd.h>
#include <gtest/gtest.h>
#include <gz/math/Quaternion.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "sim/mcb_protocol.hpp"
#include "sim/process.hpp"

namespace
{
constexpr double kDeg = 3.14159265358979323846 / 180;
constexpr double kTilt = 4 * kDeg;      // sim mcb_match braking reaches about 4 deg
constexpr double kHoldS = 0.4;          // one braking or acceleration pitch
constexpr double kSettleS = 0.15;       // tilt joint and firmware settle after a step
// Bounds. Sentry chicken mode is off (MCBV3 #162), so the barrel follows the chassis;
// with it on the peak was 0.93 deg. POSE keeps BaseTilt, whose 2 s high-pass leaks
// a held tilt into the encoder frame (4 deg * 0.4 s / 2 s = 0.8 deg).
constexpr double kFollowMin = 0.75 * kTilt;          // barrel world pitch, peak: not held
constexpr double kFollowMax = kTilt + 0.5 * kDeg;    // ... nor driven past the tilt
constexpr double kSetpointDrift = 0.1 * kDeg;  // desired_head_pitch, peak to peak
constexpr double kPoseError = 1.0 * kDeg;   // POSE head_pitch vs barrel truth, settled holds, p95

double percentile(std::vector<double> v, double q)
{
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(q * v.size()))];
}
}  // namespace

class McbChicken : public testing::Test {
protected:
  void SetUp() override
  {
    const char * binary = std::getenv("MCB_FIRMWARE_BINARY");
    const std::string elf = binary && *binary ? binary :
      (std::filesystem::path(__FILE__).parent_path().parent_path().parent_path().parent_path() /
      "firmware/MCBV3/MCB-project/build/sim/scons-release/MCB-project.elf").string();
    if (access(elf.c_str(), X_OK) != 0) GTEST_SKIP() << "build the hosted MCB firmware first";
    setenv("MCB_FIRMWARE_BINARY", elf.c_str(), 1);

    path_ = "/tmp/mcb_chicken_" + std::to_string(getpid());
    const std::string topic = "/mcb_chicken_" + std::to_string(getpid());
    // The fixed base of mcb_physics_suite becomes a pitch joint under the chassis.
    std::ofstream(path_ + ".sdf") <<
      "<sdf version='1.9'><world name='mcb_chicken'><gravity>0 0 0</gravity>"
      "<physics type='ode'><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>"
      "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>"
      "<model name='sentry'><pose>5.25 -3 0 0 0 1.5707963267948966</pose>"
      "<link name='root'><inertial><mass>15.68</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>0.47</izz></inertia></inertial></link>"
      "<link name='head'><inertial><mass>1</mass><inertia><ixx>0.04</ixx><iyy>0.04</iyy><izz>0.04</izz></inertia></inertial></link>"
      "<link name='head_pitch'><inertial><mass>0.1</mass><inertia><ixx>0.009</ixx><iyy>0.009</iyy><izz>0.009</izz></inertia></inertial></link>"
      "<joint name='tilt' type='revolute'><parent>world</parent><child>root</child><axis><xyz>0 1 0</xyz></axis></joint>"
      "<joint name='headlink' type='revolute'><parent>root</parent><child>head</child><axis><xyz>0 0 1</xyz></axis></joint>"
      "<joint name='headpitch' type='revolute'><parent>head</parent><child>head_pitch</child><axis><xyz>0 1 0</xyz>"
      "<limit><lower>-0.6</lower><upper>0.6</upper></limit></axis></joint>"
      "<plugin filename='gz-sim-joint-position-controller-system' name='gz::sim::systems::JointPositionController'>"
      "<joint_name>tilt</joint_name><topic>" << topic << "/tilt</topic>"
      // Force PID: velocity commands teleport the joint, so the link's reported rate
      // (the IMU gyro) disagrees with its motion. About 50 ms to settle, well damped.
      "<p_gain>3000</p_gain><d_gain>150</d_gain><i_gain>0</i_gain>"
      "<cmd_max>500</cmd_max><cmd_min>-500</cmd_min></plugin>"
      "<plugin filename='gz-sim-joint-state-publisher-system' name='gz::sim::systems::JointStatePublisher'>"
      "<topic>" << topic << "/joints</topic></plugin>"
      "<plugin filename='" SIM_MCB_SYSTEM "' name='sim::McbFirmwareSystem'><device_link>" << path_ <<
      "</device_link><backend>hosted</backend></plugin></model></world></sdf>";

    tilt_pub_ = gz_.Advertise<gz::msgs::Double>(topic + "/tilt");
    gz_.Subscribe(topic + "/joints", &McbChicken::on_joints, this);
    node_ = std::make_shared<rclcpp::Node>("mcb_chicken_test");
    motors_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/mcb_emulator/motors", 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {now_ = rclcpp::Time(m->header.stamp).seconds();});
    setpoint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/mcb_emulator/gimbal_setpoint", 100,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (m->position.size() > 1) setpoint_ = m->position[1];
      });
    server_ = std::make_unique<sim::LaunchTree>(
      std::vector<std::string>{SIM_GZ_SERVER, path_ + ".sdf", "-r"}, path_ + ".log");
    ASSERT_TRUE(wait([this] {
        fd_ = open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK); return fd_ >= 0;
      }, 15));
    ASSERT_TRUE(wait([this] {return now_ > 0 && truth().has;}, 15));
  }

  void TearDown() override
  {
    if (fd_ >= 0) close(fd_);
    if (server_) {
      server_->stop();
      EXPECT_EQ(server_->read_log().find("MCB firmware exited"), std::string::npos)
        << server_->read_log();
    }
    std::filesystem::remove(path_ + ".sdf");
  }

  struct Truth
  {
    bool has = false;
    double tilt = 0, yaw = 0, pitch = 0;
    // Barrel (head_pitch +x) world pitch, down positive like the wire's head_pitch.
    double world_pitch() const
    {
      const gz::math::Quaterniond q = gz::math::Quaterniond(0, tilt, 0) *
        gz::math::Quaterniond(0, 0, yaw) * gz::math::Quaterniond(0, pitch, 0);
      const auto barrel = q.RotateVector({1, 0, 0});
      return std::asin(std::clamp(-barrel.Z(), -1.0, 1.0));
    }
  };

  void on_joints(const gz::msgs::Model & model)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & j : model.joint()) {
      const double p = j.axis1().position();
      if (j.name() == "tilt") truth_.tilt = p;
      else if (j.name() == "headlink") truth_.yaw = p;
      else if (j.name() == "headpitch") truth_.pitch = p;
    }
    truth_.has = true;
  }
  Truth truth()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return truth_;
  }

  template<typename Predicate> bool wait(Predicate pred, double wall_s)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<int>(wall_s * 1000));
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      if (pred()) return true;
      if (!server_->alive()) return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }

  struct Sample { double t, world, tilt; };
  struct Run
  {
    std::vector<Sample> samples;
    std::vector<double> setpoints, pose_errors;
  };

  // Streams `packet` at 50 Hz with the chassis at `tilt` rad for `seconds` of sim time.
  void hold(const std::vector<uint8_t> & packet, double tilt, double seconds, Run * run)
  {
    gz::msgs::Double cmd;
    cmd.set_data(tilt);
    const double begin = now_;
    double last_sent = -1;
    ASSERT_TRUE(wait([&] {
        if (now_ >= last_sent + 0.02) {
          EXPECT_EQ(write(fd_, packet.data(), packet.size()), static_cast<ssize_t>(packet.size()));
          tilt_pub_.Publish(cmd);
          last_sent = now_;
        }
        const Truth t = truth();
        const bool settled = now_ >= begin + kSettleS && std::abs(t.tilt - tilt) < 0.2 * kDeg;
        for (const auto & pose : read_poses()) {
          if (run && settled) run->pose_errors.push_back(std::abs(pose.head_pitch - t.world_pitch()));
        }
        if (run) {
          run->samples.push_back({now_, t.world_pitch(), t.tilt});
          if (setpoint_) run->setpoints.push_back(*setpoint_);
        }
        return now_ >= begin + seconds;
      }, seconds * 10 + 10));
  }

  std::vector<sim::mcb_protocol::Pose> read_poses()
  {
    std::vector<sim::mcb_protocol::Pose> out;
    std::array<uint8_t, 4096> bytes{};
    const auto received = read(fd_, bytes.data(), bytes.size());
    if (received <= 0) return out;
    for (const auto & frame : parser_.feed(bytes.data(), received)) {
      if (frame.msg_type == sim::mcb_protocol::kPose) {
        out.push_back(sim::mcb_protocol::unpack<sim::mcb_protocol::Pose>(frame.payload));
      }
    }
    return out;
  }

  // Aim level, then pitch the chassis like braking and accelerating while the aim holds.
  void check(const std::vector<uint8_t> & packet, const char * path)
  {
    hold(packet, 0, 3.0, nullptr);
    Run level;
    hold(packet, 0, 0.3, &level);
    double reference = 0;
    for (const auto & s : level.samples) reference += s.world;
    reference /= level.samples.size();

    Run run;
    for (const double tilt : {kTilt, 0.0, -kTilt, 0.0}) hold(packet, tilt, kHoldS, &run);
    hold(packet, 0, 0.6, &run);

    double peak = 0, tilt_max = 0, tilt_min = 0;
    for (const auto & s : run.samples) {
      peak = std::max(peak, std::abs(s.world - reference));
      tilt_max = std::max(tilt_max, s.tilt);
      tilt_min = std::min(tilt_min, s.tilt);
    }
    ASSERT_FALSE(run.setpoints.empty());
    const auto [lo, hi] = std::minmax_element(run.setpoints.begin(), run.setpoints.end());
    std::cout << path << ": chassis tilt " << tilt_min / kDeg << ".." << tilt_max / kDeg
              << " deg; barrel world pitch peak error " << peak / kDeg
              << " deg; desired_head_pitch range " << (*hi - *lo) / kDeg
              << " deg; POSE head_pitch error p95 " << percentile(run.pose_errors, 0.95) / kDeg
              << " max " << percentile(run.pose_errors, 1.0) / kDeg << " deg over "
              << run.pose_errors.size() << " poses" << std::endl;
    // The disturbance happened: both directions reached most of the commanded tilt.
    EXPECT_GT(tilt_max, 0.9 * kTilt);
    EXPECT_LT(tilt_min, -0.9 * kTilt);
    EXPECT_GT(peak, kFollowMin);
    EXPECT_LT(peak, kFollowMax);
    EXPECT_LT(*hi - *lo, kSetpointDrift);
    ASSERT_GT(run.pose_errors.size(), 20u);
    EXPECT_LT(percentile(run.pose_errors, 0.95), kPoseError);
  }

  std::string path_;
  int fd_ = -1;
  double now_ = 0;
  std::optional<double> setpoint_;
  sim::mcb_protocol::DJISerial parser_;
  std::mutex mutex_;
  Truth truth_;
  gz::transport::Node gz_;
  gz::transport::Node::Publisher tilt_pub_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr motors_sub_, setpoint_sub_;
  std::unique_ptr<sim::LaunchTree> server_;
};

// CV_TARGET look point: AutoAimAndFireCommand -> setAngles -> applyYawSetpoint.
TEST_F(McbChicken, IdleLookHoldsJointAndReportsBaseTilt)
{
  check(sim::mcb_protocol::frame(sim::mcb_protocol::CvTarget{0.0F, 3.0F, 0.2F, 0}), "CV_TARGET");
}

// TARGET_STATE model: AimPlanner -> setAnglesWithRates, the aim controller proper.
TEST_F(McbChicken, PlannerHoldsJointAndReportsBaseTilt)
{
  sim::mcb_protocol::TargetState state;
  state.center[1] = 3.25F;
  state.center[2] = 0.2F;
  state.yaw = -1.5707963F;  // a panel faces the sentry
  state.panel[1] = 3.0F;
  state.panel[2] = 0.2F;
  check(sim::mcb_protocol::frame(state), "TARGET_STATE");
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
