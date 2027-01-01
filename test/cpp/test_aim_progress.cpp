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

  EXPECT_EQ(p.on_aim(kLag), std::nullopt);
  EXPECT_EQ(p.on_tick(kLag, true), kLag);

  const int64_t too_far = kLag + 1'000'000;
  EXPECT_EQ(p.on_aim(too_far), std::nullopt);
  EXPECT_EQ(p.on_tick(too_far, true), std::nullopt);

  EXPECT_EQ(p.on_shooter(too_far), std::nullopt);
  EXPECT_EQ(p.on_truth(too_far), too_far);
}
