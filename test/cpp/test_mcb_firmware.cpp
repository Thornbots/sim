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

#include "mcb_aim_fixture.hpp"
#include "sim/field.hpp"
#include "sim/mcb_firmware.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <optional>
#include <limits>
#include <thread>
namespace {
namespace hw = sim::mcb_firmware;
namespace wire = sim::mcb_protocol;

TEST(RefereeLauncher, ReportsRealSentryLimitsAndHeatOnTheRefereeWire) {
  hw::Referee ref;
  ref.barrel_heat = 237;
  ref.shooter_power = false;
  const auto bytes = hw::referee_frames(ref);
  wire::DJISerial parser;
  const auto frames = parser.feed(bytes.data(), bytes.size());
  const auto status = std::find_if(frames.begin(), frames.end(),
                                  [](const auto &f) { return f.msg_type == 0x0201; });
  ASSERT_NE(status, frames.end());
  ASSERT_EQ(status->payload.size(), 13u);
  EXPECT_EQ(status->payload[6] | status->payload[7] << 8, 30);
  EXPECT_EQ(status->payload[8] | status->payload[9] << 8, 260);
  EXPECT_EQ(status->payload[12] & 4, 0);
  const auto power = std::find_if(frames.begin(), frames.end(),
                                 [](const auto &f) { return f.msg_type == 0x0202; });
  ASSERT_NE(power, frames.end());
  ASSERT_EQ(power->payload.size(), 16u);
  EXPECT_EQ(power->payload[10] | power->payload[11] << 8, 237);
}

struct FakeParameter {
  std::string name;
  int64_t value;
  const std::string &get_name() const { return name; }
  int64_t as_int() const { return value; }
  bool as_bool() const { return value != 0; }
};

// The plugin's parameter callback accepts exactly what the frames can carry.
TEST(RefereeParameters, AcceptedValuesEncodeAndOthersAreRefused) {
  for (const std::string name : {"game_type", "game_stage", "stage_time_remaining", "robot_id",
                                 "current_hp", "max_hp", "hurt_armor_id",
                                 "chassis_power_limit"}) {
    SCOPED_TRACE(name);
    const auto max = hw::referee_max(name);
    ASSERT_TRUE(max);
    for (const int64_t value : {int64_t{0}, *max}) {
      const FakeParameter parameter{name, value};
      EXPECT_EQ(hw::referee_error(parameter), "");
      hw::Referee ref;
      ref.apply(parameter);
      EXPECT_NO_THROW(hw::referee_frames(ref));
    }
    for (const int64_t value : {int64_t{-1}, *max + 1}) {
      EXPECT_NE(hw::referee_error(FakeParameter{name, value}).find(name), std::string::npos);
    }
  }
  EXPECT_EQ(hw::referee_error(FakeParameter{"auto_fire", 1}), "");
}

// Offset 10 of robot status 0x0201 is the chassis power limit in watts.
TEST(RefereeParameters, ChassisPowerLimitIsSentInRobotStatus) {
  const auto sent = [](const hw::Referee &ref) {
    const auto bytes = hw::referee_frames(ref);
    wire::DJISerial parser;
    for (const auto &f : parser.feed(bytes.data(), bytes.size())) {
      if (f.msg_type == 0x0201) return std::make_pair(f.payload.at(10), f.payload.at(11));
    }
    throw std::runtime_error("no robot status frame");
  };
  hw::Referee ref;
  EXPECT_EQ(sent(ref), std::make_pair(uint8_t{80}, uint8_t{0}));
  ref.apply(FakeParameter{"chassis_power_limit", 120});
  EXPECT_EQ(sent(ref), std::make_pair(uint8_t{120}, uint8_t{0}));
  ref.apply(FakeParameter{"chassis_power_limit", 0x1234});
  EXPECT_EQ(sent(ref), std::make_pair(uint8_t{0x34}, uint8_t{0x12}));
}

TEST(RefereeParameters, AnOversizedGameTypeCannotChangeTheStage) {
  hw::Referee ref;
  ref.game_type = 20;
  EXPECT_THROW(hw::referee_frames(ref), std::out_of_range);
}

TEST(RefereeLauncher, TemporaryLockStartsAbove260AndClearsOnlyAtZero) {
  sim::RefereeLauncher launcher;
  for (int i = 0; i < 26; ++i) {ASSERT_TRUE(launcher.record_exit());}
  EXPECT_EQ(launcher.heat(), 260u);
  EXPECT_TRUE(launcher.powered());
  ASSERT_TRUE(launcher.record_exit());
  EXPECT_FALSE(launcher.powered());
  launcher.cool(8999);
  EXPECT_EQ(launcher.heat(), 3u);
  EXPECT_FALSE(launcher.powered());
  launcher.cool(9000);
  EXPECT_TRUE(launcher.powered());
}

TEST(RefereeLauncher, GameLockStartsAbove360AndSurvivesDefeat) {
  sim::RefereeLauncher launcher;
  for (int i = 0; i < 36; ++i) {launcher.record_exit();}
  EXPECT_EQ(launcher.heat(), 360u);
  launcher.on_defeat();
  EXPECT_TRUE(launcher.powered());
  for (int i = 0; i < 36; ++i) {launcher.record_exit();}
  EXPECT_FALSE(launcher.record_exit());
  launcher.on_defeat();
  launcher.cool(30'000);
  EXPECT_EQ(launcher.heat(), 0u);
  EXPECT_FALSE(launcher.powered());
}
// The board adapter and PtyLink both send through write_pty.
TEST(McbUart, AFullPtyLosesBytesAndPoseFramesResumeOnceItIsRead) {
  hw::PtyLink link("/tmp/mcb_full_pty_" + std::to_string(getpid()));
  ASSERT_EQ(fcntl(link.slave(), F_SETFL, O_NONBLOCK), 0);
  wire::Pose pose{};
  size_t lost = 0, sent = 0;
  const auto send = [&] {
    pose.x = static_cast<float>(++sent);
    const auto bytes = wire::frame(pose);
    size_t missed = 0;
    EXPECT_NO_THROW(missed = hw::write_pty(link.master(), bytes.data(), bytes.size()));
    return missed;
  };
  // Nobody reads for two minutes of POSE, far past any PTY buffer.
  for (int i = 0; i < 90 * 120; ++i) lost += send();
  EXPECT_GT(lost, 0u);
  wire::DJISerial parser;
  float newest = 0;
  size_t after = 0;
  const size_t resumed = sent;
  for (int i = 0; i < 90; ++i) {
    send();
    uint8_t data[4096];
    for (ssize_t n; (n = read(link.slave(), data, sizeof(data))) > 0;) {
      for (const auto &frame : parser.feed(data, static_cast<size_t>(n))) {
        ASSERT_EQ(frame.msg_type, wire::kPose);
        newest = wire::unpack<wire::Pose>(frame.payload).x;
        after += newest > static_cast<float>(resumed);
      }
    }
  }
  EXPECT_EQ(newest, static_cast<float>(sent));
  EXPECT_GE(after, 85u);  // the parser may lose a few frames resynchronising
}

// The firmware's yaw for a target dx ahead and dy left: it turns the barrel,
// which MCBV3's OFFSET_X_PITCH_PIVOT_TO_BARREL puts 1.9 mm left of the yaw axis.
double aim_yaw(double dy, double dx) {
  return std::atan2(dy, dx) + std::asin(-0.0019 / std::hypot(dx, dy)) - hw::kStartYaw;
}
// A TARGET_STATE for a still armor model: the MCB plans, aims at the panel
// facing the shooter and decides the shots. Ages are the wire's, at write time.
std::vector<uint8_t> state_frame(float x, float y, float z,
                                 uint8_t flags = wire::kTargetStateFlagValid,
                                 uint8_t confidence = 255,
                                 uint16_t detection_age_ms = 0,
                                 uint16_t state_age_ms = 0) {
  wire::TargetState state;
  state.center[0] = x;
  state.center[1] = y;
  state.center[2] = z;
  state.panel[0] = x - 0.25F;  // diagnostic measured panel; no invalid fallback
  state.panel[1] = y;
  state.panel[2] = z;
  state.confidence = confidence;
  state.detection_age_ms = detection_age_ms;
  state.state_age_ms = state_age_ms;
  state.flags = flags;
  return wire::frame(state);
}
// The panel facing a shooter at the origin: centre less the 0.25 m radius.
constexpr double kFacingRadius = 0.25;
const auto kSingleShotState = state_frame(3.0F, 1, 0.2F);
const auto kClearState = state_frame(0, 0, 0, wire::kTargetStateFlagClear);
using sim::mcb_aim_fixture::aligned_readings;
// A process that answers one hardware tick and then ends as `last_words` says.
// Unlike the McbFirmware tests, this needs no firmware build.
class McbFirmwareExit : public testing::Test {
protected:
  void SetUp() override {
    path_ = "/tmp/mcb_exit_" + std::to_string(getpid());
    link_ = std::make_unique<hw::PtyLink>(path_ + "_pty");
  }
  void TearDown() override {
    firmware_.reset();
    std::filesystem::remove(path_);
  }
  // Returns what step() throws when the process has long gone between ticks.
  std::string error_after(const std::string &last_words) {
    std::ofstream(path_) << "#!/bin/sh\nprintf MCB3\nhead -c 168 > /dev/null\n"
                            "head -c 48 /dev/zero\n" << last_words << "\n";
    std::filesystem::permissions(path_, std::filesystem::perms::owner_all);
    firmware_ = std::make_unique<hw::Firmware>(link_->master(), path_, "stop", true);
    firmware_->step(1, {}, {});
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    try {
      firmware_->step(1, {}, {});
    } catch (const std::runtime_error &error) {
      return error.what();
    }
    return "";
  }
  std::string path_;
  std::unique_ptr<hw::PtyLink> link_;
  std::unique_ptr<hw::Firmware> firmware_;
};
TEST_F(McbFirmwareExit, ACrashBetweenTicksIsReportedNotASigpipe) {
  EXPECT_EQ(error_after("exit 3"), "MCB firmware exited (3)");
  EXPECT_EQ(firmware_->exit_signal(), 0);
  EXPECT_FALSE(firmware_->exited_cleanly());
}
TEST_F(McbFirmwareExit, AKillBetweenTicksKeepsItsSignal) {
  EXPECT_EQ(error_after("kill -9 $$"), "MCB firmware exited (-9)");
  EXPECT_EQ(firmware_->exit_signal(), SIGKILL);
}
TEST_F(McbFirmwareExit, ACleanExitBetweenTicksReadsAsAStop) {
  EXPECT_EQ(error_after("exit 0"), "MCB firmware exited (0)");
  EXPECT_TRUE(firmware_->exited_cleanly());
}
class McbFirmware : public testing::Test {
protected:
  std::unique_ptr<hw::PtyLink> link;
  std::unique_ptr<hw::Firmware> firmware;
  hw::Referee ref;
  bool alignment_prepared = false;
  struct Run {
    std::vector<wire::Frame> frames;
    std::vector<uint32_t> shots;
    std::vector<hw::Firmware::Output> outputs;
  };
  void SetUp() override {
    const char *path = std::getenv("MCB_FIRMWARE_BINARY");
    const std::string binary = path ? path
                                    : (std::filesystem::path(__FILE__)
                                           .parent_path()
                                           .parent_path()
                                           .parent_path()
                                           .parent_path() /
                                       "firmware/MCBV3/MCB-project/build/sim/"
                                       "scons-release/MCB-project.elf")
                                          .string();
    if (access(binary.c_str(), X_OK) != 0) {
      GTEST_SKIP() << "build the hosted MCB firmware first";
    }
    link = std::make_unique<hw::PtyLink>("/tmp/mcb_test_" +
                                         std::to_string(getpid()));
    firmware =
        std::make_unique<hw::Firmware>(link->master(), binary, "stop", true);
    fcntl(link->slave(), F_SETFL, fcntl(link->slave(), F_GETFL) | O_NONBLOCK);
    ref.robot_id = 7;
  }
  void TearDown() override {
    firmware.reset();
    link.reset();
  }
  Run run(int ms, const std::vector<uint8_t> &frame = {},
          const std::array<double, 10> &readings = {}, int step_ms = 5,
          const std::vector<uint8_t> &referee_packets = {}) {
    wire::DJISerial parser;
    Run result;
    for (int tick = 0; tick < ms; tick += step_ms) {
      if (!frame.empty() && tick % 100 == 0) {
        EXPECT_EQ(write(link->slave(), frame.data(), frame.size()),
                  static_cast<ssize_t>(frame.size()));
      }
      const auto output = firmware->step(
          step_ms, readings, ref,
          tick == 0 ? referee_packets : std::vector<uint8_t>{});
      result.shots.insert(result.shots.end(), output.shots.begin(),
                          output.shots.end());
      result.outputs.push_back(output);
      uint8_t data[4096];
      while (true) {
        const auto n = read(link->slave(), data, sizeof(data));
        if (n <= 0) {
          break;
        }
        const auto frames = parser.feed(data, static_cast<size_t>(n));
        result.frames.insert(result.frames.end(), frames.begin(), frames.end());
      }
    }
    return result;
  }
  void prepare_alignment() {
    if (alignment_prepared) return;
    sim::mcb_aim_fixture::prepare_alignment(*firmware, ref);
    alignment_prepared=true;
  }
  Run run_aligned(int ms, const std::vector<uint8_t>& frame = {},
                  double x=3, double y=1, double z=.2) {
    prepare_alignment();
    return run(ms,frame,aligned_readings(x,y,z));
  }
  template <typename T> std::vector<T> messages(const Run &result) {
    std::vector<T> out;
    for (const auto &frame : result.frames) {
      if (frame.msg_type == T::kType) {
        out.push_back(wire::unpack<T>(frame.payload));
      }
    }
    return out;
  }
};
TEST_F(McbFirmware, HeaderOnlyHandshakeKeepsFirstTickAligned) {
  const auto output = firmware->step(1, {}, ref);
  EXPECT_EQ(firmware->time_ms(), 1u);
  EXPECT_TRUE(std::isfinite(output.yaw));
  EXPECT_TRUE(std::isfinite(output.forward));
}

TEST_F(McbFirmware, IndexerResumesWhenSetupBecomesInGame) {
  ref.game_stage = 2;
  run(9000);
  ref.game_stage = 4;
  const auto target = state_frame(-3.0F, 1, .2F);
  const auto result = run_aligned(500, target, -3,1,.2);
  ASSERT_FALSE(result.shots.empty()) << "the firmware never requested indexing";
  EXPECT_TRUE(std::any_of(result.outputs.begin(), result.outputs.end(),
      [](const auto &output) { return std::abs(output.motors[2]) > 100; }))
      << "shoot requests left the physical indexer stopped after SETUP";
}

TEST_F(McbFirmware, SendsPoseRefereeAndEchoesPing) {
  const auto result = run(1000, wire::frame(wire::Ping{0}));
  const auto poses = messages<wire::Pose>(result);
  const auto refs = messages<wire::RefSys>(result);
  ASSERT_GE(poses.size(), 85U);
  ASSERT_GE(refs.size(), 9U);
  EXPECT_NEAR(poses.back().x, 0.0, 1e-6);
  EXPECT_NEAR(poses.back().y, 0.0, 1e-6);
  EXPECT_EQ(refs.back().robot_id, 7);
  EXPECT_EQ(refs.back().robot_hp, 400);
  EXPECT_FALSE(messages<wire::Ping>(result).empty());
}
TEST_F(McbFirmware, IgnoresUnknownPingsAndAlwaysEchoesPeerNumbers) {
  EXPECT_TRUE(messages<wire::Ping>(run(1000, wire::frame(wire::Ping{42}))).empty());
  // No operator start is bound: every peer number must echo even in Main.
  for (uint8_t number : {6, 6, 2, 2, 4, 4, 6, 6, 2, 4, 6}) {
    SCOPED_TRACE(static_cast<int>(number));
    const auto pings = messages<wire::Ping>(run(100, wire::frame(wire::Ping{number})));
    ASSERT_EQ(pings.size(), 1U);
    EXPECT_EQ(pings.front().number, number);
  }
}
TEST_F(McbFirmware, ConsumesFakeSensors) {
  // Fixed fake poses cannot respond to motor torque; isolate sensor decoding.
  ref.game_stage = 1;
  const auto poses = messages<wire::Pose>(
      run(200, {}, {0.25, 0.5, 0.1, 0.2, 0.7, 0.3, 0.4, 0.1, 0.2, 0.0}));
  ASSERT_FALSE(poses.empty());
  EXPECT_NEAR(poses.back().x, 0.25, 1e-5);
  EXPECT_NEAR(poses.back().y, 0.5, 1e-6);
  EXPECT_NEAR(poses.back().vel_x, 0.1, 1e-6);
  EXPECT_NEAR(poses.back().vel_y, 0.2, 1e-6);
  EXPECT_NEAR(poses.back().head_yaw, 0.7 + hw::kStartYaw, 0.01);
}
TEST_F(McbFirmware, BothTeamsRoundTripFieldDisplacementVelocityAndHeading) {
  ref.game_stage = 1;
  for (const int id : {7, 107}) {
    ref.robot_id = id;
    hw::GzHardware hardware;
    const double start = (id > 100 ? sim::field::kBlueStart : sim::field::kRedStart)[0];
    hardware.pos = {start, 1.2};
    hardware.vel = {-0.2, 0.4};
    hardware.chassis_yaw = hw::kStartYaw;
    hardware.yaw_joint[0] = 0.2;
    hardware.seen_odom = hardware.seen_joints = true;
    hardware.maybe_boot();
    ASSERT_TRUE(hardware.boot.has_value());
    EXPECT_NEAR((*hardware.boot)[2], hw::kStartYaw, 1e-12);
    hardware.pos = {start + 0.6, 0.9};
    const auto readings = firmware->gz_readings(hardware, ref);
    EXPECT_NEAR(readings[0], 0.6, 1e-12);
    EXPECT_NEAR(readings[1], -0.3, 1e-12);
    EXPECT_NEAR(readings[4], 0.2, 1e-12);
    const auto poses = messages<wire::Pose>(run(200, {}, readings));
    ASSERT_FALSE(poses.empty());
    EXPECT_NEAR(poses.back().x, 0.6, 1e-5);
    EXPECT_NEAR(poses.back().y, -0.3, 1e-5);
    EXPECT_NEAR(poses.back().vel_x, hardware.vel[0], 1e-5);
    EXPECT_NEAR(poses.back().vel_y, hardware.vel[1], 1e-5);
    EXPECT_NEAR(poses.back().head_yaw, hw::kStartYaw + 0.2, 0.01);
  }
}
class McbPitchBoot : public McbFirmware, public testing::WithParamInterface<double> {};
TEST_P(McbPitchBoot, PosePitchRoundTripsTheGazeboJointThroughMotorFeedback) {
  ref.game_stage = 1;
  for (const double pitch : {GetParam(), 0.0, -0.2, 0.2, 0.0}) {
    std::array<double, 10> readings{};
    readings[8] = pitch;
    const auto poses = messages<wire::Pose>(run(100, {}, readings));
    ASSERT_FALSE(poses.empty());
    EXPECT_NEAR(poses.back().head_pitch, pitch, 2 * hw::kPi / 8192 / 3);
  }
}
INSTANTIATE_TEST_SUITE_P(PitchBoot, McbPitchBoot, testing::Values(0.0, -0.2, 0.2));
TEST_F(McbFirmware, AimsAtTheFacingPanelAndFiresFromATargetState) {
  const auto result = run_aligned(1000, state_frame(3.0F, 1, 0.2F));
  EXPECT_NEAR(result.outputs.back().yaw, aim_yaw(1.0, 3.0 - kFacingRadius), 1e-3);
  EXPECT_TRUE(std::isfinite(result.outputs.back().pitch));
  EXPECT_GE(result.shots.size(), 3U);
}
// At 5 m a 0.018 rad bias mismatch with the firmware (alone ~0.09 m, with the old 22 m/s
// ~0.10 m) misses the panel's 0.0625 m half-height, so nothing fires. A 1 m/s speed
// mismatch alone is only ~0.03 m; test_mcb_aim checks the speed.
TEST_F(McbFirmware, FiresAtAFarPanelWhenTheReferenceMatchesTheFirmware) {
  const auto result = run_aligned(1000, state_frame(5.0F, 1, 0.2F), 5, 1, .2);
  EXPECT_GE(result.shots.size(), 3U);
}
TEST_F(McbFirmware, RefereeHeatLimitsSustainedFireAfterTenHzBurst) {
  const auto result = run_aligned(20'000, kSingleShotState);
  ASSERT_GE(result.shots.size(), 60u);
  const uint32_t start = result.shots.front();
  for (size_t i = 1; i < result.shots.size(); ++i) {
    EXPECT_GE(result.shots[i] - result.shots[i - 1], 100u);
  }
  const auto cold_end = std::lower_bound(result.shots.begin(), result.shots.end(), start + 1000);
  EXPECT_EQ(cold_end - result.shots.begin(), 10);
  const auto steady_start = std::lower_bound(result.shots.begin(), result.shots.end(), start + 10'000);
  EXPECT_NEAR(result.shots.end() - steady_start, 30, 1);
}
TEST_F(McbFirmware, IdleLookPointHoldsAimAfterExpiryAndNeverFires) {
  const auto packet = wire::frame(wire::CvTarget{3.0F, 1, 0.2F, 0});
  ASSERT_EQ(write(link->slave(), packet.data(), packet.size()),
            static_cast<ssize_t>(packet.size()));
  const auto result = run(150);
  EXPECT_TRUE(result.shots.empty());
  EXPECT_NEAR(result.outputs.back().yaw, aim_yaw(1.0, 3.0), 1e-5);
}
TEST_F(McbFirmware, AlignedRequestHasNoMinimumFireDelay) {
  run(200);  // Let referee, motor feedback and command scheduling become ready.
  const auto start = firmware->time_ms();
  const auto packet = state_frame(3.0F, 1, 0.2F);
  ASSERT_EQ(write(link->slave(), packet.data(), packet.size()),
            static_cast<ssize_t>(packet.size()));
  const auto result = run_aligned(200);
  ASSERT_FALSE(result.shots.empty());
  EXPECT_LT(result.shots.front() - start, 10U);
}
TEST_F(McbFirmware, AHeldStateOutranksTheIdleLookPoint) {
  run(200);
  const auto state = state_frame(3.0F, 1, 0.2F);
  ASSERT_EQ(write(link->slave(), state.data(), state.size()),
            static_cast<ssize_t>(state.size()));
  run(50);
  const auto idle = wire::frame(wire::CvTarget{-3.0F, -2, 0.2F, 0});
  ASSERT_EQ(write(link->slave(), idle.data(), idle.size()),
            static_cast<ssize_t>(idle.size()));
  const auto result = run(100);
  EXPECT_NEAR(result.outputs.back().yaw, aim_yaw(1.0, 3.0 - kFacingRadius), 1e-3);
}
TEST_F(McbFirmware, UnassignedStateCannotUseMeasuredPanelFallback) {
  const auto result = run(500, state_frame(3.0F, 1, 0.2F, 0));
  EXPECT_TRUE(result.shots.empty());
  EXPECT_GT(std::abs(hw::wrap(result.outputs.back().yaw - aim_yaw(1.0, 3.0-kFacingRadius))), .1);
}
TEST_F(McbFirmware, ConfidenceAndDetectionAgeAreDiagnosticOnly) {
  const auto doubtful = run_aligned(500, state_frame(3.0F, 1, 0.2F, wire::kTargetStateFlagValid, 100));
  EXPECT_FALSE(doubtful.shots.empty());
  EXPECT_NEAR(doubtful.outputs.back().yaw, aim_yaw(1.0, 3.0 - kFacingRadius), 1e-3);
  const auto stale = run_aligned(500, state_frame(3.0F, 1, 0.2F, wire::kTargetStateFlagValid, 255, 200));
  EXPECT_FALSE(stale.shots.empty());
  EXPECT_NEAR(stale.outputs.back().yaw, aim_yaw(1.0, 3.0 - kFacingRadius), 1e-3);
}
TEST_F(McbFirmware, FirstChamberExitHasTimedLatencyWithoutEmptyingTheNext) {
  prepare_alignment();
  sim::mcb_motor::Plant plant;
  sim::mcb_motor::ProjectileExit exit;
  const auto readings=aligned_readings();
  std::vector<uint32_t> requested, exited;
  double peak_balls = 0;
  const auto packet = kSingleShotState;
  for (int ms = 0; ms < 3400; ++ms) {
    if (ms == 3000) {  // one request from a freshly homed, loaded chamber
      ASSERT_EQ(write(link->slave(), packet.data(), packet.size()),
                static_cast<ssize_t>(packet.size()));
    }
    const auto feedback = plant.feedback(readings, 0, 0, 0, 0.001);
    const auto output = firmware->step(1, readings, ref, feedback);
    plant.commands = output.motors;
    requested.insert(requested.end(), output.shots.begin(), output.shots.end());
    if (!output.shots.empty()) {
      ASSERT_EQ(write(link->slave(), kClearState.data(), kClearState.size()),
                static_cast<ssize_t>(kClearState.size()));
    }
    for (uint32_t i = exit.update(feedback[2]); i > 0; --i) exited.push_back(firmware->time_ms());
    peak_balls = std::max(peak_balls, -plant.angle[2] / (2 * hw::kPi * exit.kShaftTurnsPerBall));
    if (ms == 2999) {
      ASSERT_TRUE(exited.empty()) << "pre-indexing fired a ball";
      ASSERT_TRUE(requested.empty());
    }
  }
  ASSERT_EQ(requested.size(), 1U);
  ASSERT_EQ(exited.size(), 1U);
  EXPECT_NEAR(static_cast<double>(exited.front()) - requested.front(), 20.0, 3.0);
  // Correct output-shaft dynamics must not empty the following chamber while
  // settling at 1.20. The motor test independently retains overshoot counting.
  EXPECT_GE(peak_balls, 1 + exit.kRestAt - exit.kRestTolerance);
  EXPECT_LT(peak_balls, 1 + exit.kRestAt + exit.kExitTravel);
  RecordProperty("peak_chambers", peak_balls);
  RecordProperty("first_exit_delay_ms", exited.front() - requested.front());
  RecordProperty("exit_travel_chambers", exit.kExitTravel);
}
TEST_F(McbFirmware, SettledSingleFeedsEachKeepTheMeasuredExitLatency) {
  prepare_alignment();
  sim::mcb_motor::Plant plant;
  sim::mcb_motor::ProjectileExit exit;
  std::vector<uint32_t> requests, exits;
  const auto packet = kSingleShotState;
  for (int ms = 0; ms < 4400; ++ms) {
    if (ms >= 3000 && (ms - 3000) % 500 == 0) {
      ASSERT_EQ(write(link->slave(), packet.data(), packet.size()),
                static_cast<ssize_t>(packet.size()));
    }
    const auto feedback = plant.feedback(aligned_readings(), 0, 0, 0, .001);
    const auto output = firmware->step(1, aligned_readings(), ref, feedback);
    plant.commands = output.motors;
    requests.insert(requests.end(), output.shots.begin(), output.shots.end());
    if (!output.shots.empty()) {
      ASSERT_EQ(write(link->slave(), kClearState.data(), kClearState.size()),
                static_cast<ssize_t>(kClearState.size()));
    }
    for (auto n = exit.update(feedback[2]); n > 0; --n) exits.push_back(firmware->time_ms());
    if (ms == 2999) {
      ASSERT_TRUE(requests.empty());
      ASSERT_TRUE(exits.empty()) << "pre-indexing fired a ball";
    }
  }
  ASSERT_EQ(requests.size(), 3U);
  ASSERT_EQ(exits.size(), requests.size());
  for (size_t i = 0; i < exits.size(); ++i)
    EXPECT_NEAR(static_cast<double>(exits[i]) - requests[i], 20.0, 3.0) << "shot " << i;
}
TEST_F(McbFirmware, ContinuousFeedExitsFollowPhysicalChambersWithoutSettling) {
  prepare_alignment();
  namespace motor = sim::mcb_motor;
  motor::Plant plant;
  motor::ProjectileExit exit;
  std::vector<double> exit_positions;
  std::vector<uint32_t> requests, exits;
  const auto packet = state_frame(3.0F, 1, 0.2F);
  for (int ms = 0; ms < 7000; ++ms) {
    if (ms >= 3000 && ms % 25 == 0) {
      ASSERT_EQ(write(link->slave(), packet.data(), packet.size()),
                static_cast<ssize_t>(packet.size()));
    }
    const auto feedback = plant.feedback(aligned_readings(), 0, 0, 0, 0.001);
    const auto output = firmware->step(1, aligned_readings(), ref, feedback);
    plant.commands = output.motors;
    requests.insert(requests.end(), output.shots.begin(), output.shots.end());
    for (auto n = exit.update(feedback[2]); n > 0; --n) {
      exits.push_back(firmware->time_ms());
      exit_positions.push_back(-plant.angle[2] / (2 * motor::kPi * exit.kShaftTurnsPerBall));
    }
    if (ms == 2999) {
      ASSERT_TRUE(exits.empty()) << "pre-indexing fired a ball";
      ASSERT_TRUE(requests.empty());
    }
  }
  ASSERT_GE(requests.size(), 36U);
  EXPECT_LE(requests.size(), 40U);  // four seconds at up to 10 Hz
  ASSERT_GE(exits.size(), 10U);  // the old rest-only detector reports just one
  EXPECT_NEAR(static_cast<double>(exits.front()) - requests.front(), 20.0, 3.0);
  for (size_t i = 0; i < exit_positions.size(); ++i) {
    const double chamber = exit.kRestAt + exit.kExitTravel + i;
    EXPECT_GE(exit_positions[i], chamber - 1.0 / 8192 / exit.kShaftTurnsPerBall);
    EXPECT_LT(exit_positions[i], chamber + 0.1);  // one 1 ms plant step at speed
  }
  RecordProperty("fire_requests", requests.size());
  RecordProperty("physical_exits", exits.size());
}
TEST_F(McbFirmware, PhysicalCanSpeedChangesFirmwareMotorOutputs) {
  firmware->set_mode(3);
  hw::Firmware::Output still{}, moving{};
  sim::mcb_motor::Plant plant;
  for (int i = 0; i < 200; ++i) {
    still = firmware->step(1, {}, ref, plant.feedback({}, 0, 0, 0, 0.001), {0, 1, 0});
  }
  for (int i = 0; i < 200; ++i) {
    moving = firmware->step(1, {}, ref, plant.feedback({}, 1, 0, 0, 0.001), {0, 1, 0});
  }
  EXPECT_GT(still.motors[6], 0);
  EXPECT_LT(moving.motors[6], still.motors[6]);
  EXPECT_LT(still.motors[8], 0);
  EXPECT_GT(moving.motors[8], still.motors[8]);
}
TEST_F(McbFirmware, RelocalizationPreservesRawPoseAndHeldAim) {
  const auto aim = wire::frame(wire::CvTarget{3.0F, 1, 0.2F, 0});
  const auto before = run(200, aim);
  const auto after = run(100, wire::frame(wire::Relocalize{1.25F, -0.75F}));
  const auto pings = messages<wire::Ping>(after);
  ASSERT_EQ(pings.size(), 1U);
  EXPECT_EQ(pings.front().number, 7);
  const auto poses = messages<wire::Pose>(after);
  ASSERT_FALSE(poses.empty());
  EXPECT_NEAR(poses.back().x, 0.0, 1e-6);
  EXPECT_NEAR(poses.back().y, 0.0, 1e-6);
  EXPECT_NEAR(after.outputs.back().yaw, before.outputs.back().yaw, 1e-6);
  EXPECT_NEAR(after.outputs.back().pitch, before.outputs.back().pitch, 1e-6);
  const auto moving = run(100, aim, {0.25, 0.5});
  const auto moving_poses = messages<wire::Pose>(moving);
  ASSERT_FALSE(moving_poses.empty());
  EXPECT_NEAR(moving_poses.back().x, 0.25, 1e-6);
  EXPECT_NEAR(moving_poses.back().y, 0.5, 1e-6);
  EXPECT_NEAR(moving.outputs.back().yaw, aim_yaw(0.5, 2.75), 1e-6);
}
TEST_F(McbFirmware, RejectedRelocalizationHasNoAck) {
  const auto result = run(100, wire::frame(wire::Relocalize{
      std::numeric_limits<float>::quiet_NaN(), 0.0F}));
  EXPECT_TRUE(messages<wire::Ping>(result).empty());
}
TEST_F(McbFirmware, RejectsCorruptTargetState) {
  auto packet = state_frame(2, 0, 0.2F);
  packet.back() ^= 0xff;
  EXPECT_TRUE(run(500, packet).shots.empty());
}
TEST_F(McbFirmware, RejectsWrongSizedTargetStateAndTheRetiredCvTargetFormat) {
  auto payload = wire::pack(wire::TargetState{});
  payload.insert(payload.end(), 4, 0);
  EXPECT_TRUE(
      run(500, wire::encode_frame(wire::kTargetState, payload)).shots.empty());
  // No old-format fallback: a 15-byte CV_TARGET (x, y, z, delay_ms, flags) is not an aim.
  auto old = wire::pack(wire::CvTarget{3.0F, 1, 0.2F, 0});
  old.insert(old.begin() + 12, {100, 0});
  ASSERT_EQ(old.size(), 15U);
  const auto result = run(300, wire::encode_frame(wire::kCvTarget, old));
  EXPECT_TRUE(result.shots.empty());
  EXPECT_GT(std::abs(hw::wrap(result.outputs.back().yaw - aim_yaw(1.0, 3.0))), 0.1);
}
TEST_F(McbFirmware, ReportsZones) {
  ref.restoration_zone = true;
  ref.central_buff_zone = true;
  const auto refs = messages<wire::RefSys>(run(200));
  ASSERT_FALSE(refs.empty());
  EXPECT_EQ(refs.back().booleans & 0x30, 0x30);
}
TEST_F(McbFirmware, ForwardsDamageHp) {
  run(200);
  ref.current_hp = 380;
  ref.hurt_armor_id = 2;
  const auto refs = messages<wire::RefSys>(run(200));
  ASSERT_FALSE(refs.empty());
  EXPECT_EQ(refs.back().robot_hp, 380);
}
TEST_F(McbFirmware, ReportsHitAngleRelativeToChassisHeading) {
  run(100);  // Establish the previous HP before delivering damage.

  // The IMU sees head yaw (0.45 rad); the encoder sees 0.05 rad, leaving
  // a nonzero chassis heading of 0.4 rad at the hit and REF_SYS sample.
  const std::array<double, 10> left_hit{0, 0, 0, 0, 0.45, 0, 0.05};
  ref.current_hp = 380;
  ref.hurt_armor_id = 1;
  // Check the one hit-bearing sample across two reports, independent of slot phase.
  auto refs = messages<wire::RefSys>(run(201, {}, left_hit, 1));
  ASSERT_FALSE(refs.empty());
  EXPECT_EQ(std::count_if(refs.begin(), refs.end(), [](const auto & sample) {
    return std::abs(sample.delta_angle_got_hit_in - hw::kPi / 2) < 1e-5;
  }), 1);

  refs = messages<wire::RefSys>(run(100, {}, left_hit));
  ASSERT_FALSE(refs.empty());
  EXPECT_FLOAT_EQ(refs.back().delta_angle_got_hit_in, 123.0F);

  // Repeat on the right armor with a different nonzero head/chassis heading.
  const std::array<double, 10> right_hit{0, 0, 0, 0, 0.61, 0, 0.06};
  ref.current_hp = 360;
  ref.hurt_armor_id = 3;
  refs = messages<wire::RefSys>(run(200, {}, right_hit, 1));
  ASSERT_FALSE(refs.empty());
  EXPECT_EQ(std::count_if(refs.begin(), refs.end(), [](const auto & sample) {
    return std::abs(sample.delta_angle_got_hit_in + hw::kPi / 2) < 1e-5;
  }), 1);

  refs = messages<wire::RefSys>(run(100, {}, right_hit));
  ASSERT_FALSE(refs.empty());
  EXPECT_FLOAT_EQ(refs.back().delta_angle_got_hit_in, 123.0F);
}
TEST_F(McbFirmware, LatchesLatestHitUntilRefSysAndConsumesIt) {
  run(100);  // Seed HP before injecting damage between periodic reports.

  run(30, {}, {}, 5);
  const std::array<double, 10> first_hit{0, 0, 0, 0, 0.45, 0, 0.05};
  ref.current_hp = 380;
  ref.hurt_armor_id = 1;
  auto event = run(5, {}, first_hit, 5, hw::referee_frames(ref));
  EXPECT_TRUE(messages<wire::RefSys>(event).empty());

  // Several 1 ms control cycles clear the instantaneous hit flag before report.
  run(25, {}, first_hit, 5);

  const std::array<double, 10> latest_hit{0, 0, 0, 0, 0.8, 0, 0.05};
  ref.current_hp = 360;
  ref.hurt_armor_id = 3;
  event = run(5, {}, latest_hit, 5, hw::referee_frames(ref));
  EXPECT_TRUE(messages<wire::RefSys>(event).empty());

  // Head and encoder both move: chassis heading changes from 0.75 to 0.79 rad.
  const std::array<double, 10> report_heading{0, 0, 0, 0, 0.85, 0, 0.06};
  const auto report = run(40, {}, report_heading, 5);
  const auto refs = messages<wire::RefSys>(report);
  ASSERT_FALSE(refs.empty());
  EXPECT_NEAR(refs.back().delta_angle_got_hit_in,
              -hw::kPi / 2 - 0.04, 2e-5);

  const auto consumed = messages<wire::RefSys>(run(100, {}, report_heading));
  ASSERT_FALSE(consumed.empty());
  EXPECT_FLOAT_EQ(consumed.back().delta_angle_got_hit_in, 123.0F);
}
TEST_F(McbFirmware, ClearingTurnToHitFlagCancelsActiveHitTurn) {
  run(200);
  const auto target_x = 3.0F;
  const auto patrol = wire::kCvTargetFlagTurnToHit;
  const auto initial_target = wire::frame(
      wire::CvTarget{target_x, 1, 0.2F, patrol});
  const std::array<double, 10> hit_readings{0, 0, 0, 0, 0.45, 0, 0.05};
  const auto aimed = run(100, initial_target, hit_readings);
  EXPECT_NEAR(aimed.outputs.back().yaw, aim_yaw(1.0, 3.0), 1e-5);

  ref.current_hp = 380;
  ref.hurt_armor_id = 1;
  const auto hit_turn = run(5, {}, hit_readings, 5, hw::referee_frames(ref));
  ASSERT_FALSE(hit_turn.outputs.empty());
  const double hit_yaw = 0.4 + hw::kPi / 2;
  const double encoder_quantum = 2 * hw::kPi / 8192 / sim::mcb_motor::kYawRatio;
  EXPECT_NEAR(hw::wrap(hit_turn.outputs.back().yaw - hit_yaw), 0, encoder_quantum);
  EXPECT_TRUE(hit_turn.shots.empty());

  const auto clear_target = wire::frame(
      wire::CvTarget{target_x, 1, 0.2F, 0});
  const auto resumed_aim = run(5, clear_target, hit_readings);
  ASSERT_FALSE(resumed_aim.outputs.empty());
  EXPECT_NEAR(resumed_aim.outputs.back().yaw, aim_yaw(1.0, 3.0), 1e-5);
  EXPECT_GT(std::abs(hw::wrap(resumed_aim.outputs.back().yaw - hit_yaw)), 1.0);
  EXPECT_TRUE(resumed_aim.shots.empty());
}
TEST_F(McbFirmware, StageBlocksFire) {
  ref.game_stage = 0;
  EXPECT_TRUE(run(500, state_frame(2, 0, 0.2F)).shots.empty());
}
TEST_F(McbFirmware, SwitchUpFollowsNavGoalsAfterTheStageGate) {
  ref.game_stage = 0;
  firmware->set_mode(1);  // remote right switch up schedules AutoDriveCommand
  const auto doorway = wire::frame(wire::NavGoal{
      static_cast<float>(sim::field::kRedStart[0]), -0.635F});
  const auto waiting = run(300, doorway).outputs.back();
  EXPECT_NEAR(std::hypot(waiting.right, waiting.forward), 0.0, 1e-6);
  EXPECT_NEAR(waiting.spin, 0.0, 1e-6);
  run(100, wire::frame(wire::Relocalize{
      static_cast<float>(sim::field::kRedStart[0]),
      static_cast<float>(sim::field::kRedStart[1])}));
  auto output = run(200, doorway).outputs.back();
  EXPECT_LT(std::hypot(output.right, output.forward), 0.05);  // 3v3 before IN_GAME
  EXPECT_NEAR(output.spin, 0.0, 1e-6);
  ref.game_stage = 4;
  output = run(300, doorway).outputs.back();
  EXPECT_GT(std::hypot(output.right, output.forward), 0.1);
  // The Starting Zone doorway is narrower than the spin sweep: travel holds a quarter turn.
  EXPECT_NEAR(output.spin, 0.0, 0.5);
}
TEST_F(McbFirmware, AutoDriveWaitsForAbsoluteRelocalization) {
  firmware->set_mode(2);
  const auto goal = wire::frame(wire::NavGoal{
      static_cast<float>(sim::field::kRedStart[0] + 1),
      static_cast<float>(sim::field::kRedStart[1] - 1)});
  const auto waiting = run(300, goal).outputs.back();
  EXPECT_NEAR(waiting.right, 0.0, 1e-6);
  EXPECT_NEAR(waiting.forward, 0.0, 1e-6);
  run(100, wire::frame(wire::Relocalize{
      static_cast<float>(sim::field::kRedStart[0]),
      static_cast<float>(sim::field::kRedStart[1])}));
  auto output = run(300, goal).outputs.back();
  EXPECT_GT(output.right, 0);
  EXPECT_LT(output.forward, 0);
  EXPECT_NEAR(output.spin, 0.0, 0.5);
  // A goal at the robot's own position: it has arrived, so it spins.
  output = run(300, wire::frame(wire::NavGoal{
      static_cast<float>(sim::field::kRedStart[0]),
      static_cast<float>(sim::field::kRedStart[1])})).outputs.back();
  EXPECT_GT(output.spin, 1);
}
} // namespace

// CV_TARGET carries only the two permission bits (1 and 2); TARGET_STATE
// carries the same patrol permission as its bit 1.
class McbPatrolFlag : public McbFirmware, public testing::WithParamInterface<uint8_t> {};
TEST_P(McbPatrolFlag, IdleLookPointAimsAndNeverRequestsShots) {
  run(200);
  const auto result = run(300, wire::frame(wire::CvTarget{3.0F, 1, 0.2F, GetParam()}));
  EXPECT_NEAR(result.outputs.back().yaw, aim_yaw(1.0, 3.0), 1e-5);
  EXPECT_TRUE(std::isfinite(result.outputs.back().pitch));
  EXPECT_TRUE(result.shots.empty());
}
TEST_P(McbPatrolFlag, PatrolAfterExpiryRequiresItsPermissionBit) {
  run(200);
  const auto aimed = run(100, wire::frame(wire::CvTarget{3.0F, 1, 0.2F, GetParam()}));
  const auto expired = run(500);
  const double swing = std::abs(hw::wrap(expired.outputs.back().yaw - aimed.outputs.back().yaw));
  if (GetParam() & wire::kCvTargetFlagTypeCBasedPatrol) {
    EXPECT_GT(swing, 0.05);
  } else {
    EXPECT_LT(swing, 1e-5);
  }
}
TEST_P(McbPatrolFlag, PatrolAfterATargetStateExpiresRequiresItsPermissionBit) {
  run(200);
  const uint8_t flags = wire::kTargetStateFlagValid |
      (GetParam() & wire::kCvTargetFlagTypeCBasedPatrol);
  const auto aimed = run(100, state_frame(3.0F, 1, 0.2F, flags));
  // The state is held until its age reaches 0.5 s, then patrol follows its permission.
  const auto expired = run(900);
  const double swing = std::abs(hw::wrap(expired.outputs.back().yaw - aimed.outputs.back().yaw));
  if (flags & wire::kTargetStateFlagTypeCBasedPatrol) {
    EXPECT_GT(swing, 0.05);
  } else {
    EXPECT_LT(swing, 1e-5);
  }
}
TEST_P(McbPatrolFlag, DamageTurnRequiresItsPermissionBit) {
  run(200);
  const auto frame = wire::frame(wire::CvTarget{3.0F, 1, 0.2F, GetParam()});
  run(100, frame);
  ref.current_hp = 380;
  ref.hurt_armor_id = 1;
  const auto hit = run(100, frame);
  const double expected = (GetParam() & wire::kCvTargetFlagTurnToHit) ? hw::kPi / 2 : aim_yaw(1.0, 3.0);
  EXPECT_NEAR(hit.outputs.back().yaw, expected, 1e-5);
}
TEST_P(McbPatrolFlag, StageGateStillBlocksFire) {
  run(200);
  ref.game_stage = 0;
  run(100);  // Deliver the next periodic referee frame before asking to fire.
  const uint8_t flags = wire::kTargetStateFlagValid |
      (GetParam() & wire::kCvTargetFlagTypeCBasedPatrol);
  EXPECT_TRUE(run(500, state_frame(3.0F, 1, 0.2F, flags)).shots.empty());
}
INSTANTIATE_TEST_SUITE_P(AllFlags, McbPatrolFlag, testing::Values<uint8_t>(0x00, 0x02, 0x04, 0x06));

TEST_F(McbFirmware, ParkedWheelControllerBrakesMotion) {
  sim::mcb_motor::Plant plant;
  const auto feedback = plant.feedback({}, 0, .3, 0, .001);
  hw::Firmware::Output output{};
  for (int i = 0; i < 20; ++i) output = firmware->step(5, {}, ref, feedback);
  double power = 0;
  for (int i = 0; i < 4; ++i) power += output.motors[6 + i] * plant.speed[6 + i];
  EXPECT_LT(power, 0) << "A parked powered chassis must brake wheel motion";
}

// Main's parked hold is a zero wheel-velocity setpoint with no latched pose,
// so neither a navigation correction nor a displacement commands translation.
// Spin is not checked: main's keyboard peek release schedules beyblade at boot.
TEST_F(McbFirmware, ParkedHoldHasNoPositionTarget) {
  run(200);
  const auto corrected = run(100, wire::frame(wire::Relocalize{1.25F, -.75F}));
  const auto displaced = run(100, {}, {0, .05});
  for (const auto *result : {&corrected, &displaced}) {
    EXPECT_NEAR(result->outputs.back().right, 0, 1e-6);
    EXPECT_NEAR(result->outputs.back().forward, 0, 1e-6);
  }
}

TEST_F(McbFirmware, ImmediateFireDuringFirstLatencyIntervalDoesNotWrapTimer) {
  run(60);  // Arm the initial cooldown, still below the indexing latency.
  const auto result = run_aligned(60, state_frame(3.0F, 1, .2F));
  EXPECT_FALSE(result.shots.empty());
}

TEST_F(McbFirmware, MeasuredMissBlocksFireUntilAligned) {
  const auto packet=state_frame(3,1,.2f);
  EXPECT_TRUE(run(200,packet).shots.empty());
  EXPECT_FALSE(run_aligned(200,packet).shots.empty());
}
TEST_F(McbFirmware, ClearOverridesValidAndReleaseTrackIdentity) {
  run_aligned(200,state_frame(3,1,.2f));
  auto clear=wire::TargetState{};
  clear.flags=wire::kTargetStateFlagClear|wire::kTargetStateFlagValid;
  clear.track_id=999;
  clear.center[0]=std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(run_aligned(200,wire::frame(clear)).shots.empty());
}
