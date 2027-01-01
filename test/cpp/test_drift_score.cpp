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

#include "sim/drift_score.hpp"

using sim::drift::backend_stall;
using sim::drift::jerk_limit;

TEST(DriftScore, ALiveBackendIsNotStalled)
{
  EXPECT_EQ(backend_stall(39.5, 10.0, 40.0), "");
}

TEST(DriftScore, ABackendSilentSinceTheStartIsStalled)
{
  EXPECT_NE(backend_stall(std::nullopt, 10.0, 40.0), "");
  EXPECT_NE(backend_stall(9.9, 10.0, 11.0), "");
}

TEST(DriftScore, ABackendThatStoppedPartWayIsStalled)
{
  EXPECT_NE(backend_stall(25.0, 10.0, 40.0), "");
}

TEST(DriftScore, AnUncorrectedJerkFails)
{
  for (double jerk : {0.25, 0.3, 0.5, 0.8}) {EXPECT_LT(jerk_limit(jerk), jerk);}
}

TEST(DriftScore, AJerkNeverExcusesABadPose)
{
  EXPECT_DOUBLE_EQ(jerk_limit(5.0), sim::drift::kMaxTruthError);
  EXPECT_DOUBLE_EQ(jerk_limit(0.01), sim::drift::kJerkFloor);
}
