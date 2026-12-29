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

#include <gtest/gtest.h>

#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <regex>
#include <string>

#include "sim/combat.hpp"
#include "sim/mcb_aim.hpp"
#include "sim/target_odometry.hpp"
namespace {
aim::TargetInput target() {
  aim::TargetInput in;
  in.center = {3, 0, .3f};
  in.yaw = aim::PI_F;
  in.radius = {.25f, .25f};
  in.valid = true;
  in.track_id = 1;
  return in;
}
using sim::mcb_aim::Pose;
using sim::mcb_aim::Standin;
std::string firmware_source(const std::string & name) {
  std::ifstream in(std::string(SIM_FIRMWARE_JETSON_DIR) + "/" + name);
  EXPECT_TRUE(in) << name;
  return {std::istreambuf_iterator<char>(in), {}};
}
// Shots in 5 s at a parked target whose reported centre alternates by `step` every 50 ms.
int shots_with_alternating_centre(float step) {
  Standin s;
  int shots = 0;
  for (uint32_t ms = 0; ms < 5000; ++ms) {
    if (ms % 50 == 0) {
      auto in = target();
      in.center.y = ms % 100 == 0 ? 0 : step;
      s.on_state(ms, in);
    }
    shots += s.tick(ms, Pose{}).fire.has_value();
  }
  return shots;
}
}  // namespace
// makeTuning() is private to a command that needs the board's drivers, so read its source: a
// field it starts to set, or a value it changes, must be copied into sentry_tuning().
TEST(McbAim, TuningIsTheSentryFirmwares) {
  const auto source = firmware_source("AutoAimAndFireCommand.cpp");
  const auto begin = source.find("AutoAimAndFireCommand::makeTuning(");
  ASSERT_NE(begin, std::string::npos);
  const auto body = source.substr(begin, source.find("\n}", begin) - begin);
  std::map<std::string, std::string> assigned;
  const std::regex assignment(R"(\bt\.(\w+)\s*=\s*([^;]+);)");
  for (std::sregex_iterator i(body.begin(), body.end(), assignment), end; i != end; ++i) {
    assigned[(*i)[1]] = (*i)[2];
  }
  const std::map<std::string, std::string> known{
    {"firmware_latency_s", "FIRING_LATENCY_TIME * 0.001f"}, {"v_muzzle_mps", "muzzleMps"},
    {"ballistics", "Projections::ballisticModel(muzzleMps)"},
    {"jump_hold_m", "AIM_JUMP_HOLD_M"}, {"jump_hold_s", "AIM_JUMP_HOLD_S"}};
  EXPECT_EQ(assigned, known) << "makeTuning() changed: update sim::mcb_aim::sentry_tuning()";
  const auto header = firmware_source("AutoAimAndFireCommand.hpp");
  // The first definition of each is the SENTRY branch's.
  const auto constant = [&](const std::string & name) {
      std::smatch match;
      EXPECT_TRUE(std::regex_search(
          header, match, std::regex("\\b" + name + R"(\s*=\s*([0-9.]+)f?\s*;)"))) << name;
      return match.empty() ? -1.0f : std::stof(match[1]);
    };
  const auto tuning = Standin{}.config().tuning;
  EXPECT_FLOAT_EQ(tuning.jump_hold_m, constant("AIM_JUMP_HOLD_M"));
  EXPECT_FLOAT_EQ(tuning.jump_hold_s, constant("AIM_JUMP_HOLD_S"));
  EXPECT_FLOAT_EQ(tuning.firmware_latency_s, constant("FIRING_LATENCY_TIME") * 0.001f);
}
TEST(McbAim, AJumpingModelHoldsFireAsTheSentryDoes) {
  const int steady = shots_with_alternating_centre(0);
  EXPECT_GT(steady, 30);
  EXPECT_EQ(shots_with_alternating_centre(.005f), steady);
  EXPECT_LE(shots_with_alternating_centre(.015f), 1);
}
TEST(McbAim, SentryTuningAndContinuousFiveMsPlans) {
  EXPECT_DOUBLE_EQ(aim::AimTuning{}.v_muzzle_mps, sim::combat::kMuzzleSpeed);
  EXPECT_FLOAT_EQ(aim::AimTuning{}.firmware_latency_s, .020f);
  EXPECT_FLOAT_EQ(aim::AimTuning{}.replan_period_s, .005f);
  EXPECT_TRUE(aim::AimTuning{}.chase);
  Standin s;
  auto in = target();
  in.velocity = {0, 2, 0};
  s.on_state(0, in);
  auto a = s.tick(0, Pose{});
  ASSERT_TRUE(a.aim);
  EXPECT_TRUE(a.replanned);
  for (uint32_t ms = 1; ms < 5; ++ms) {
    const auto b = s.tick(ms, Pose{});
    EXPECT_FALSE(b.replanned);
    ASSERT_TRUE(b.aim);
    EXPECT_GT(b.aim->y, a.aim->y);
  }
  EXPECT_TRUE(s.tick(5, Pose{}).replanned);
}
TEST(McbAim, IdealGimbalFiresWithoutConfidenceDwellOrDetectionAgeGates) {
  Standin s;
  auto in = target();
  in.confidence = 0;
  in.detection_age_s = 65;
  s.on_state(0, in);
  const auto a = s.tick(0, Pose{});
  ASSERT_TRUE(a.aim);
  ASSERT_TRUE(a.fire);
  EXPECT_NEAR(a.fire->request_s, 0, 1e-9);
  EXPECT_NEAR(a.fire->latency_s, .020, 1e-8);
  EXPECT_FALSE(s.tick(1, Pose{}).fire);
  EXPECT_FALSE(s.tick(99, Pose{}).fire);
  EXPECT_TRUE(s.tick(100, Pose{}).fire);
}
TEST(McbAim, FiringWindowStartsColdAndSustainedFireIsHeatLimited) {
  Standin s;
  s.set_firing_window(100, 20'100);
  int sustained = 0;
  int cold = 0;
  for (uint32_t ms = 0; ms < 20'200; ++ms) {
    if (ms % 100 == 0) {s.on_state(ms, target());}
    if (s.tick(ms, Pose{}).fire) {
      ASSERT_GE(ms, 100u);
      ASSERT_LT(ms, 20'100u);
      if (ms < 1100) {++cold;}
      if (ms >= 10'100) {++sustained;}
    }
  }
  EXPECT_EQ(cold, 10);
  EXPECT_EQ(sustained, 30);
  s.set_firing_window(20'200, 20'300);
  EXPECT_TRUE(s.tick(20'200, Pose{}).fire);
}
TEST(McbAim, MeasuredMissBlocksEveryRequestAndDoesNotFreezeReplans) {
  Standin s;
  s.on_state(0, target());
  for (uint32_t ms = 0; ms < 100; ++ms) {
    const auto out = s.tick(ms, Pose{}, aim::GimbalMotion{1, 0, 0, 0});
    EXPECT_FALSE(out.fire);
    EXPECT_EQ(out.replanned, ms % 5 == 0);
  }
}
TEST(McbAim, ClearWinsAndIdleResumesWithoutAnOldPendingShot) {
  Standin s;
  s.on_state(0, target());
  s.tick(0, Pose{});
  s.on_idle(1, {1, 2, .2f});
  auto clear = target();
  clear.clear = true;
  clear.track_id = 7;
  clear.center.x = std::numeric_limits<float>::quiet_NaN();
  s.on_state(1, clear);
  const auto out = s.tick(1, Pose{});
  EXPECT_FALSE(s.holding_state());
  EXPECT_FALSE(out.fire);
  ASSERT_TRUE(out.aim);
  EXPECT_FLOAT_EQ(out.aim->x, 1);
  EXPECT_FLOAT_EQ(out.aim->y, 2);
}
TEST(McbAim, ReceiptExpirySurvivesRolloverAndIgnoresUnassignedFrames) {
  Standin s;
  auto in = target();
  in.state_age_s = 3;
  const uint32_t start = UINT32_MAX - 300;
  s.on_state(start, in);
  EXPECT_TRUE(s.tick(start + 599, Pose{}).aim);
  in.valid = false;
  s.on_state(start + 599, in);
  s.on_idle(start + 600, {1, 2, .2f});
  const auto out = s.tick(start + 600, Pose{});
  EXPECT_FALSE(s.holding_state());
  ASSERT_TRUE(out.aim);
  EXPECT_FLOAT_EQ(out.aim->x, 1);
  EXPECT_FALSE(s.tick(start + 800, Pose{}).aim);
}
TEST(McbAim, InvalidInputCannotAssignOrUseTheRetiredPanelFallback) {
  Standin s;
  auto in = target();
  in.valid = false;
  in.panel = {2, 1, .3f};
  s.on_state(0, in);
  EXPECT_FALSE(s.tick(0, Pose{}).aim);
  EXPECT_FALSE(s.holding_state());
}
TEST(McbAim, ClearAndReassignmentPreserveThePhysicalIndexerRateLimit) {
  Standin s;
  s.on_state(0, target());
  ASSERT_TRUE(s.tick(0, Pose{}).fire);
  auto clear = target();
  clear.clear = true;
  s.on_state(1, clear);
  EXPECT_FALSE(s.tick(1, Pose{}).fire);
  s.on_state(2, target());
  EXPECT_FALSE(s.tick(2, Pose{}).fire);
  EXPECT_FALSE(s.tick(99, Pose{}).fire);
  EXPECT_TRUE(s.tick(100, Pose{}).fire);
}
TEST(McbAim, FireDisabledPreservesAimingAndShooterCompensation) {
  sim::mcb_aim::Config config;
  config.fire_enabled = false;
  Standin a(config), b(config);
  a.on_state(0, target());
  b.on_state(0, target());
  Pose moving;
  moving.vel_y = 2;
  const auto still = a.tick(0, Pose{}), led = b.tick(0, moving);
  ASSERT_TRUE(still.aim && led.aim);
  EXPECT_FALSE(still.fire);
  EXPECT_FALSE(led.fire);
  EXPECT_LT(led.aim->y, still.aim->y - .01);
}

// FireDisabled... above pins only the sign; this pins the size, on both axes.
TEST(McbAim, ShooterVelocityShiftsAimByOneFlightTime) {
  sim::mcb_aim::Config config;
  Standin a(config), b(config);
  auto in = target();
  in.center = {4, -2, .3f};  // 3 m ahead of an off-origin shooter
  a.on_state(0, in);
  b.on_state(0, in);
  Pose rest;
  rest.x = 1;
  rest.y = -2;
  Pose moving = rest;
  moving.vel_x = .8;
  moving.vel_y = 2;
  const auto still = a.tick(0, rest), led = b.tick(0, moving);
  ASSERT_TRUE(still.aim && led.aim);
  const double seconds_x = (still.aim->x - led.aim->x) / moving.vel_x;
  const double seconds_y = (still.aim->y - led.aim->y) / moving.vel_y;
  EXPECT_NEAR(seconds_x, seconds_y, 1e-3);
  // The near panel is 2.75 m away: drag and motion stay within these bounds.
  const double no_drag_s = 2.75 / config.tuning.v_muzzle_mps;
  EXPECT_GT(seconds_y, .9 * no_drag_s);
  EXPECT_LT(seconds_y, 1.4 * no_drag_s);
}

TEST(McbAim, SpinCutoutMatchesFirmwareAcrossThresholdAndRefresh) {
  Standin standin;
  aim::AimControl firmware;
  uint32_t ms = 0;
  uint32_t next_request_ms = 0;
  for (float rate : {0.f, aim::SHOT_GATING_RAD_S, aim::SHOT_GATING_RAD_S + .001f,
      9.f, -9.f, -aim::SHOT_GATING_RAD_S - .001f, -aim::SHOT_GATING_RAD_S, 0.f})
  {
    auto in = target();
    in.yaw += .2f;
    in.yaw_rate = rate;
    standin.on_state(ms, in);
    firmware.observe(ms, in);
    const auto p = firmware.tick(ms, {}, {});
    const auto out = standin.tick(ms, Pose{});
    ASSERT_TRUE(p.valid && out.aim);
    EXPECT_FLOAT_EQ(out.aim->x, p.aim.x);
    EXPECT_FLOAT_EQ(out.aim->y, p.aim.y);
    const bool expected = ms >= next_request_ms && firmware.can_fire(ms, {}, {},
      {p.yaw, p.pitch, p.yaw_rate, p.pitch_rate});
    EXPECT_EQ(out.fire.has_value(), expected);
    if (expected) {next_request_ms = ms + subsystems::kSentryShotIntervalMs;}
    if (std::abs(rate) > aim::SHOT_GATING_RAD_S) {
      EXPECT_NEAR(out.aim->y, 0, 1e-6);
    } else if (rate != 0) {
      EXPECT_GT(std::abs(out.aim->y), .001);
    }
    ms += 25;
  }
}

TEST(McbAim, ExplicitShotGatingStillFiresAtAStationaryPanel) {
  sim::mcb_aim::Config config;
  config.tuning.chase = false;
  Standin s(config);
  s.on_state(0, target());
  EXPECT_TRUE(s.tick(0, Pose{}).fire);
}

TEST(PointShooter, VelocityInParentRotatesRootTwistToOdom) {
  builtin_interfaces::msg::Time stamp;
  // yaw = 90 deg, path_angle = 0 deg (moving along odom +Y at 1.5 m/s)
  const auto msg = sim::make_target_odometry(
    stamp, "odom", 0.0, 0.0, 0.0, 0.0, 0.4, 0.0, M_PI / 2.0, 1.5, 0.0);
  EXPECT_NEAR(msg.twist.twist.linear.x, 1.5, 1e-9);
  EXPECT_NEAR(msg.twist.twist.linear.y, 0.0, 1e-9);
  const auto parent_vel = sim::velocity_in_parent(msg);
  EXPECT_NEAR(parent_vel.x, 0.0, 1e-9);
  EXPECT_NEAR(parent_vel.y, 1.5, 1e-9);
}
