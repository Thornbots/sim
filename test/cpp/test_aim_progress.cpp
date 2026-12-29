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

#include "sim/aim_progress.hpp"

using sim::AimProgress;

TEST(AimProgress, TickWaitsForItsAim) {
  AimProgress p;
  p.on_truth(2);
  p.on_shooter(2);
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_tick(2, true));
  EXPECT_EQ(p.on_aim(1), 1);
  EXPECT_EQ(p.on_aim(2), 2);
}

TEST(AimProgress, AimMayArriveBeforeItsTick) {
  AimProgress p;
  p.on_truth(2);
  p.on_shooter(2);
  EXPECT_FALSE(p.on_aim(1));
  EXPECT_FALSE(p.on_aim(2));
  EXPECT_EQ(p.on_tick(1, true), 1);
  EXPECT_EQ(p.on_tick(2, true), 2);
}

TEST(AimProgress, TickWithoutAnAimCountsAtOnce) {
  AimProgress p;
  p.on_truth(2);
  p.on_shooter(2);
  EXPECT_EQ(p.on_tick(1, false), 1);
  EXPECT_EQ(p.on_tick(2, false), 2);
}

// Such a tick still can't be reported ahead of one whose aim is outstanding.
TEST(AimProgress, TicksCompleteInOrder) {
  AimProgress p;
  p.on_truth(2);
  p.on_shooter(2);
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_tick(2, false));
  EXPECT_EQ(p.on_aim(1), 2);
}

TEST(AimProgress, LostAimDoesNotHoldTheClock) {
  AimProgress p;
  p.on_truth(2);
  p.on_shooter(2);
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_tick(2, true));
  EXPECT_EQ(p.on_aim(2), 2);
}

TEST(AimProgress, LostTickDoesNotHoldTheClock) {
  AimProgress p;
  p.on_truth(2);
  p.on_shooter(2);
  EXPECT_FALSE(p.on_aim(1));
  EXPECT_FALSE(p.on_aim(2));
  EXPECT_EQ(p.on_tick(2, true), 2);
}

TEST(AimProgress, TickWaitsForTruthAndShooter) {
  AimProgress p;
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_aim(1));
  EXPECT_FALSE(p.on_truth(1));
  EXPECT_EQ(p.on_shooter(1), 1);
}

TEST(AimProgress, LostTruthOrShooterDoesNotHoldTheClock) {
  AimProgress p;
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_tick(2, true));
  EXPECT_FALSE(p.on_aim(2));
  EXPECT_FALSE(p.on_truth(2));
  EXPECT_EQ(p.on_shooter(2), 2);
}
