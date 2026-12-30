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
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_tick(2, true));
  EXPECT_EQ(p.on_aim(1), 1);
  EXPECT_EQ(p.on_aim(2), 2);
}

TEST(AimProgress, AimMayArriveBeforeItsTick) {
  AimProgress p;
  EXPECT_FALSE(p.on_aim(1));
  EXPECT_FALSE(p.on_aim(2));
  EXPECT_EQ(p.on_tick(1, true), 1);
  EXPECT_EQ(p.on_tick(2, true), 2);
}

TEST(AimProgress, TickWithoutAnAimCountsAtOnce) {
  AimProgress p;
  EXPECT_EQ(p.on_tick(1, false), 1);
  EXPECT_EQ(p.on_tick(2, false), 2);
}

// Such a tick still can't be reported ahead of one whose aim is outstanding.
TEST(AimProgress, TicksCompleteInOrder) {
  AimProgress p;
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_tick(2, false));
  EXPECT_EQ(p.on_aim(1), 2);
}

TEST(AimProgress, LostAimDoesNotHoldTheClock) {
  AimProgress p;
  EXPECT_FALSE(p.on_tick(1, true));
  EXPECT_FALSE(p.on_tick(2, true));
  EXPECT_EQ(p.on_aim(2), 2);
}

TEST(AimProgress, LostTickDoesNotHoldTheClock) {
  AimProgress p;
  EXPECT_FALSE(p.on_aim(1));
  EXPECT_FALSE(p.on_aim(2));
  EXPECT_EQ(p.on_tick(2, true), 2);
}

TEST(AimProgress, Healthy60HzTruthNeverStalls1000HzClock) {
  AimProgress p;
  constexpr int64_t kStepNs = 2'000'000;
  constexpr int64_t kTruthPeriodNs = 16'666'667;
  constexpr int64_t kPacePeriodNs = 25'000'000;
  int64_t next_truth_ns = 0, last_progress_ns = 0, tick_ns = 0;
  for (int64_t sim_ns = 0; sim_ns <= 2'000'000'000; sim_ns += kStepNs) {
    while (next_truth_ns <= sim_ns) {
      if (auto d = p.on_truth(next_truth_ns)) last_progress_ns = *d;
      if (auto d = p.on_shooter(next_truth_ns)) last_progress_ns = *d;
      next_truth_ns += kTruthPeriodNs;
    }
    while (tick_ns <= sim_ns) {
      if (auto d = p.on_aim(tick_ns)) last_progress_ns = *d;
      if (auto d = p.on_tick(tick_ns, true)) last_progress_ns = *d;
      tick_ns += 1'000'000;
    }
    ASSERT_LT(sim_ns - last_progress_ns, kPacePeriodNs) << "stalled at sim_ns=" << sim_ns;
  }
}

TEST(AimProgress, SlowTruthReaderHoldsClockBeforeQueueOverflows) {
  AimProgress p;
  constexpr int64_t kLag = AimProgress::kMaxTruthLagNs;
  EXPECT_EQ(p.on_truth(0), std::nullopt);
  EXPECT_EQ(p.on_shooter(0), std::nullopt);
  EXPECT_EQ(p.on_aim(0), std::nullopt);
  EXPECT_EQ(p.on_tick(0, true), 0);

  // Within kLag, ticks still advance.
  EXPECT_EQ(p.on_aim(kLag), std::nullopt);
  EXPECT_EQ(p.on_tick(kLag, true), kLag);

  // Past kLag (well below depth-10 60 Hz overflow at ~167 ms), clock is held.
  const int64_t too_far = kLag + 1'000'000;
  EXPECT_EQ(p.on_aim(too_far), std::nullopt);
  EXPECT_EQ(p.on_tick(too_far, true), std::nullopt);

  // Once both truth and shooter catch up, the held tick is released.
  EXPECT_EQ(p.on_shooter(too_far), std::nullopt);
  EXPECT_EQ(p.on_truth(too_far), too_far);
}
