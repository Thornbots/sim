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
#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include "sim/cv_head_aim_core.hpp"
#include "sim/mcb_motor.hpp"
#include "sim/field.hpp"
#include "sim/mcb_sensors.hpp"
namespace motor = sim::mcb_motor;

TEST(McbMotor, ProjectileExitCountsOneBallPerFeedFromRest) {
  motor::ProjectileExit exit;
  unsigned shots = 0;
  double at = 0;  // balls
  const auto go = [&](double to, int settle = 20) {
    const double step = (to > at ? 1 : -1) / 64.0;
    while ((to - at) * step > 0) {
      at += std::copysign(std::min(std::abs(step), std::abs(to - at)), step);
      shots += exit.update(motor::packet(-at * exit.kShaftTurnsPerBall * 2 * motor::kPi, 0, 0));
    }
    for (int i = 0; i < settle; ++i)
      shots += exit.update(motor::packet(-at * exit.kShaftTurnsPerBall * 2 * motor::kPi, 0, 0));
  };
  go(0.2);
  EXPECT_EQ(shots, 0u);
  go(1.2);
  EXPECT_EQ(shots, 1u);
  go(0.9);
  go(1.2);
  EXPECT_EQ(shots, 1u);
  go(2.2);
  EXPECT_EQ(shots, 2u);
  go(6.2, 0);
  EXPECT_EQ(shots, 6u);
  go(4.2);
  go(6.2);
  EXPECT_EQ(shots, 6u);
  go(7 + exit.kRestAt + exit.kExitTravel + 0.01, 0);
  EXPECT_EQ(shots, 8u);
  go(7.2);
  EXPECT_EQ(shots, 8u);
}

TEST(McbMotor, ProjectilePlanesCountFromMechanicalHomeWithoutStationaryArming) {
  motor::ProjectileExit exit;
  unsigned shots = 0;
  for (int step = 1; step <= 1000; ++step) {
    const double balls = 3.2 * step / 1000;
    shots += exit.update(motor::packet(-balls * exit.kShaftTurnsPerBall * 2 * motor::kPi, 0, 0));
  }
  EXPECT_EQ(shots, 3u);
  for (int step = 999; step >= 0; --step) {
    const double balls = 3.2 * step / 1000;
    shots += exit.update(motor::packet(-balls * exit.kShaftTurnsPerBall * 2 * motor::kPi, 0, 0));
  }
  EXPECT_EQ(shots, 3u);
}

TEST(McbMotor, EncodesDjiSignedFeedbackAndWrapsEncoder) {
  const auto data = motor::packet(-motor::kPi / 2, -100 * motor::kPi / 30, -2);
  EXPECT_EQ((data[0] << 8) | data[1], 6144);
  EXPECT_EQ(static_cast<int16_t>((data[2] << 8) | data[3]), -100);
  EXPECT_EQ(static_cast<int16_t>((data[4] << 8) | data[5]), -1638);
  EXPECT_EQ(data[6], 25);
}

TEST(McbMotor, ChassisForceUsesCurrentAndHasCorrectAxes) {
  motor::Plant plant;
  plant.commands = {0, 0, 0, 0, 0, 0, 819, 819, -819, -819};
  auto force = plant.chassis_wrench();
  EXPECT_GT(force[0], 10);
  EXPECT_NEAR(force[1], 0, 1e-12);
  EXPECT_NEAR(force[2], 0, 1e-12);
  plant.commands = {0, 0, 0, 0, 0, 0, -819, 819, 819, -819};
  force = plant.chassis_wrench();
  EXPECT_GT(force[1], 10);
  EXPECT_NEAR(force[0], 0, 1e-12);
  plant.commands = {0, 0, 0, 0, 0, 0, -819, -819, -819, -819};
  force = plant.chassis_wrench();
  EXPECT_GT(force[2], 0);
  EXPECT_NEAR(force[0], 0, 1e-12);
  EXPECT_NEAR(force[1], 0, 1e-12);
}

TEST(McbMotor, SpeedFeedbackClosesTheDriveLoopAndPitchHasBackEmf) {
  motor::Plant plant;
  const auto data = plant.feedback({}, 1, 0, 0, 0.001);
  EXPECT_GT(static_cast<int16_t>((data[6][2] << 8) | data[6][3]), 1000);
  EXPECT_GT(static_cast<int16_t>((data[7][2] << 8) | data[7][3]), 1000);
  EXPECT_LT(static_cast<int16_t>((data[8][2] << 8) | data[8][3]), -1000);
  plant.commands[1] = -2000;
  const auto still = plant.gimbal_effort(0, 0);
  const auto moving = plant.gimbal_effort(0, 1);
  EXPECT_GT(still[1], 0);
  EXPECT_LT(moving[1], still[1]);
}
TEST(McbMotor, TractionLimitUsesTheSimulatedRobotMass) {
  motor::Plant plant;
  plant.commands = {0, 0, 0, 0, 0, 0, 16000, 16000, -16000, -16000};
  const auto light = plant.chassis_wrench(5);
  const auto heavy = plant.chassis_wrench(10);
  EXPECT_NEAR(heavy[0], 2 * light[0], 1e-9);
  EXPECT_NEAR(light[1], 0, 1e-9);
}

TEST(McbMotor, AuxiliaryRotorAcceleratesAndReturnsMeasuredCurrent) {
  motor::Plant plant;
  plant.commands[4] = 819;
  motor::Feedback data{};
  for (int i = 0; i < 100; ++i) data = plant.feedback({}, 0, 0, 0, 0.001);
  EXPECT_GT(plant.speed[4], 30);
  EXPECT_GT(static_cast<int16_t>((data[4][2] << 8) | data[4][3]), 0);
  EXPECT_EQ(static_cast<int16_t>((data[4][4] << 8) | data[4][5]), 819);
}

TEST(McbMotor, IndexerUsesOutputShaftDynamicsAndC610CurrentUnits) {
  motor::Plant plant;
  plant.commands[2] = -4000;  // C610: -4 A, not C620's -4.88 A
  const auto data = plant.feedback({}, 0, 0, 0, 0.001);
  EXPECT_DOUBLE_EQ(plant.current[2], -4);
  EXPECT_NEAR(plant.speed[2] / 36, -312.5 * 0.001, 1e-12);
  EXPECT_NEAR(plant.angle[2] / 36, -312.5 * 0.001 * 0.001, 1e-12);
  EXPECT_NEAR(plant.rotor_torque(2), -1.25 / 36, 1e-12);
  EXPECT_NEAR(plant.rotor_torque(2) * plant.speed[2],
              -1.25 * plant.speed[2] / 36, 1e-12);
  EXPECT_EQ(static_cast<int16_t>((data[2][4] << 8) | data[2][5]), -4000);
  EXPECT_EQ(static_cast<int16_t>((data[2][2] << 8) | data[2][3]),
            static_cast<int16_t>(std::round(-11.25 * 30 / motor::kPi)));
}

TEST(McbMotor, IndexerSupplyLimitsCurrentAndAllowsRegenerativeBraking) {
  struct Case { double output_speed; int16_t command; double amps; };
  for (const auto &sample : std::array<Case, 7>{{
           {0, -20000, -10}, {0, 20000, 10},
           {50, 10000, 2.38 / 0.906}, {-50, -10000, -2.38 / 0.906},
           {50, -10000, -10}, {-50, 10000, 10}, {60, 0, -1.944 / 0.906}}}) {
    SCOPED_TRACE(sample.output_speed);
    SCOPED_TRACE(sample.command);
    motor::Plant plant;
    plant.angle[2] = -100;
    plant.speed[2] = sample.output_speed * 36;
    plant.commands[2] = sample.command;
    const auto data = plant.feedback({}, 0, 0, 0, .001);
    EXPECT_NEAR(plant.current[2], sample.amps, 1e-12);
    EXPECT_NEAR((plant.speed[2] / 36 - sample.output_speed) / .001,
                .3125 * sample.amps / .004, 1e-9);
    EXPECT_EQ(static_cast<int16_t>((data[2][4] << 8) | data[2][5]),
              static_cast<int16_t>(std::round(sample.amps * 1000)));
    const double voltage = .906 * plant.current[2] + .4324 * sample.output_speed;
    EXPECT_LE(std::abs(voltage), 24 + 1e-12);
  }
}

TEST(McbMotor, IndexerCoastsWithoutInventingTheOldRotorViscousLoad) {
  motor::Plant plant;
  plant.angle[2] = -100;
  plant.speed[2] = -12 * 36;
  plant.feedback({}, 0, 0, 0, .001);
  EXPECT_NEAR(plant.current[2], 0, 1e-12);
  EXPECT_DOUBLE_EQ(plant.speed[2], -12 * 36);
}

TEST(McbMotor, PassiveRollingResistanceDissipatesEveryChassisAxis) {
  motor::Plant plant;
  for (const auto &v : std::array<std::array<double, 3>, 6>{
           {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0},
            {0, 0, 1}, {0, 0, -1}}}) {
    plant.feedback({}, v[0], v[1], v[2], .001);
    const auto f = plant.chassis_wrench();
    EXPECT_LT(f[0] * v[0] + f[1] * v[1] + f[2] * v[2], 0);
  }
  plant.feedback({}, 0, 0, 0, .001);
  const auto rest = plant.chassis_wrench();
  EXPECT_DOUBLE_EQ(rest[0], 0);
  EXPECT_DOUBLE_EQ(rest[1], 0);
  EXPECT_DOUBLE_EQ(rest[2], 0);
  plant.rolling_resistance = 0;
  plant.feedback({}, 1, 0, 0, .001);
  EXPECT_DOUBLE_EQ(plant.chassis_wrench()[0], 0);
}

TEST(McbSensors, ImuSamplesAreEightTicksOld) {
  sim::McbImuDelay imu;
  for (int tick = 0; tick < 30; ++tick) {
    const auto sample = imu.sample(tick * .01, tick * .02);
    EXPECT_DOUBLE_EQ(sample[0], std::max(0, tick - 8) * .01);
    EXPECT_DOUBLE_EQ(sample[1], std::max(0, tick - 8) * .02);
  }
}

TEST(McbMotor, LoadedIndexerHomesAgainstAStopAndCanAdvanceForward) {
  motor::Plant plant;
  plant.commands[2] = 4000;
  motor::Feedback data{};
  for (int tick = 0; tick < 200; ++tick) data = plant.feedback({}, 0, 0, 0, .001);
  EXPECT_EQ(plant.angle[2], 0);
  EXPECT_EQ(plant.speed[2], 0);
  EXPECT_EQ(static_cast<int16_t>((data[2][4] << 8) | data[2][5]), 4000);
  plant.commands[2] = -4000;
  for (int tick = 0; tick < 200; ++tick) plant.feedback({}, 0, 0, 0, .001);
  EXPECT_LT(plant.angle[2], -2 * motor::kPi);
}

TEST(BootTranslation, BothTeamsStartAtZeroAndKeepFieldDisplacementAxes) {
  for (double start : {sim::field::kRedStart[0], sim::field::kBlueStart[0]}) {
    SCOPED_TRACE(start);
    sim::BootTranslation origin;
    origin.observe(start, 0.0);
    const auto boot = origin.relative(start, 0.0);
    EXPECT_DOUBLE_EQ(boot[0], 0.0);
    EXPECT_DOUBLE_EQ(boot[1], 0.0);
    origin.observe(start + 0.6, -0.3);
    const auto moved = origin.relative(start + 0.6, -0.3);
    EXPECT_NEAR(moved[0], 0.6, 1e-12);
    EXPECT_NEAR(moved[1], -0.3, 1e-12);
    const auto returned = origin.relative(start, 0.0);
    EXPECT_DOUBLE_EQ(returned[0], 0.0);
    EXPECT_DOUBLE_EQ(returned[1], 0.0);
  }
}

#ifdef SIM_FIRMWARE_GIMBAL_CONSTANTS
TEST(McbMotor, PitchZeroAndLimitsMatchTheFirmwareSentry) {
  std::ifstream in(SIM_FIRMWARE_GIMBAL_CONSTANTS);
  ASSERT_TRUE(in) << SIM_FIRMWARE_GIMBAL_CONSTANTS;
  std::stringstream text;
  text << in.rdbuf();
  const std::string source = text.str();
  const auto sentry = source.find("#elif defined(SENTRY)");
  ASSERT_NE(sentry, std::string::npos);
  const auto end = source.find("#elif", sentry + 1);
  const std::string block = source.substr(sentry, end - sentry);
  std::smatch match;
  ASSERT_TRUE(std::regex_search(
      block, match, std::regex(R"(PITCH_OFFSET\s*=\s*(-?[0-9.]+)f?\s*;)")));
  EXPECT_NEAR(motor::kPitchOffset, std::stod(match[1]), 1e-9);
  const auto degrees = [&](const std::string &name) {
    std::smatch m;
    EXPECT_TRUE(std::regex_search(
        block, m, std::regex(name + R"(\s*=\s*PI_CONST\s*/\s*180\s*\*\s*([0-9.]+)\s*;)"))) << name;
    return m.size() > 1 ? std::stod(m[1]) : NAN;
  };
  EXPECT_NEAR(sim::cv_head_aim::kPitchUpper, degrees("MAX_PITCH_UP") * M_PI / 180, 1e-6);
  EXPECT_NEAR(sim::cv_head_aim::kPitchLower, -degrees("MAX_PITCH_DOWN") * M_PI / 180, 1e-6);
}
#endif
