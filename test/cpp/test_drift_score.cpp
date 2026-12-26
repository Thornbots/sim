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
  // The old rule passed any correction of at most 0.4 m, so also none at all.
  for (double jerk : {0.25, 0.3, 0.5, 0.8}) {EXPECT_LT(jerk_limit(jerk), jerk);}
}

TEST(DriftScore, AJerkNeverExcusesABadPose)
{
  EXPECT_DOUBLE_EQ(jerk_limit(5.0), sim::drift::kMaxTruthError);
  EXPECT_DOUBLE_EQ(jerk_limit(0.01), sim::drift::kJerkFloor);
}
