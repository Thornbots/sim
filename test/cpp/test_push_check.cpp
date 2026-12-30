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

#include "sim/push_check.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <limits>

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
using Error = std::optional<double>;

// A 10 s push of good samples, each changed by `edit`.
std::vector<std::string> push(const std::function<void(int, Error &, Error &)> & edit)
{
  sim::PushCheck check(100.0, 0.05);
  for (int i = 1; i <= 200; ++i) {
    Error heading = 0.001, map = 0.05;
    edit(i, heading, map);
    check.add(100.0 + 0.05 * i, heading, map);
  }
  return check.failures(0.0175, 0.15);
}
}  // namespace

TEST(PushCheck, AcceptsGoodSamplesAndASingleLoss)
{
  EXPECT_TRUE(push([](int, Error &, Error &) {}).empty());
  EXPECT_TRUE(push([](int i, Error & h, Error &) {if (i == 50) {h.reset();}}).empty());
}

TEST(PushCheck, OneNonFiniteErrorFails)
{
  EXPECT_EQ(push([](int i, Error & h, Error &) {if (i == 50) {h = kNan;}}).size(), 1u);
  EXPECT_EQ(push([](int i, Error &, Error & m) {if (i == 50) {m = kNan;}}).size(), 1u);
  EXPECT_FALSE(push([](int i, Error & h, Error &) {if (i == 50) {h = INFINITY;}}).empty());
}

TEST(PushCheck, ALostTransformFails)
{
  // 4 samples in a row are 98% coverage, so only the gap shows them.
  EXPECT_EQ(
    push([](int i, Error & h, Error &) {if (i >= 50 && i < 54) {h.reset();}}).size(), 1u);
  EXPECT_FALSE(push([](int i, Error &, Error & m) {if (i > 190) {m.reset();}}).empty());
  EXPECT_FALSE(push([](int i, Error &, Error & m) {if (i < 10) {m.reset();}}).empty());
}

TEST(PushCheck, TooFewSamplesFail)
{
  // Every other sample leaves no long gap, so only the coverage shows it.
  EXPECT_EQ(push([](int i, Error & h, Error &) {if (i % 2) {h.reset();}}).size(), 1u);
  EXPECT_FALSE(sim::PushCheck(0.0, 0.05).failures(1, 1).empty());
  sim::PushCheck cut(0.0, 0.05);
  cut.add(0.05, 0.0, 0.0);
  cut.finish(5.0);
  EXPECT_EQ(cut.failures(1, 1).size(), 2u);
}

TEST(PushCheck, LargeErrorsFail)
{
  EXPECT_EQ(push([](int i, Error & h, Error &) {if (i == 50) {h = -0.02;}}).size(), 1u);
  EXPECT_EQ(push([](int i, Error &, Error & m) {if (i == 50) {m = 0.2;}}).size(), 1u);
}

TEST(PushCheck, FreshNeedsARecentFiniteAge)
{
  EXPECT_TRUE(sim::fresh(0.1, 0.1));
  EXPECT_FALSE(sim::fresh(0.11, 0.1));
  EXPECT_FALSE(sim::fresh(-0.01, 0.1));
  EXPECT_FALSE(sim::fresh(kNan, 0.1));
}
