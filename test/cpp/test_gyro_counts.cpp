// Copyright 2026 Thornbots. SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "sim/gyro_counts.hpp"

namespace {
using sim::GyroCounts;

std::array<double, 3> on_axis(size_t axis, double counts) {
  std::array<double, 3> rates{};
  rates[axis] = counts / GyroCounts::kPerRadS;
  return rates;
}

TEST(GyroCounts, SlowConstantRateAddsUp) {
  for (size_t axis = 0; axis < 3; ++axis) {
    for (const double rate : {0.23, -0.23, 0.01, -0.01, 0.49, -0.49}) {
      SCOPED_TRACE(testing::Message() << "axis " << axis << " rate " << rate);
      GyroCounts gyro;
      std::array<double, 3> sum{};
      for (int sample = 1; sample <= 30000; ++sample) {
        const auto counts = gyro.sample(on_axis(axis, rate));
        for (size_t i = 0; i < 3; ++i) sum[i] += counts[i];
        ASSERT_NEAR(sum[axis], rate * sample, 0.5 + 1e-6) << "sample " << sample;
      }
      EXPECT_EQ(sum[(axis + 1) % 3], 0);
      EXPECT_EQ(sum[(axis + 2) % 3], 0);
    }
  }
}

TEST(GyroCounts, OrdinaryRatesStayWithinOneCount) {
  GyroCounts gyro;
  for (int sample = 0; sample < 30000; ++sample) {
    const double t = sample * 1e-3;
    const std::array<double, 3> rates{0.4 * std::sin(7 * t), -0.3 * std::cos(3 * t),
                                      9 * std::sin(0.5 * t)};
    const auto counts = gyro.sample(rates);
    for (size_t axis = 0; axis < 3; ++axis)
      ASSERT_LE(std::abs(counts[axis] - std::round(rates[axis] * GyroCounts::kPerRadS)), 1)
          << "axis " << axis << " sample " << sample;
  }
}

TEST(GyroCounts, NewBoardStartsWithNoRemainder) {
  GyroCounts gyro;
  gyro.sample(on_axis(2, 0.4));
  gyro = GyroCounts{};
  EXPECT_EQ(gyro.sample(on_axis(2, 0.4))[2], 0);
  EXPECT_EQ(gyro.sample(on_axis(2, 0.4))[2], 1);
}

TEST(GyroCounts, SaturationLeavesNothingToRepay) {
  for (const double sign : {1.0, -1.0}) {
    GyroCounts gyro;
    for (int sample = 0; sample < 1000; ++sample)
      EXPECT_EQ(gyro.sample(on_axis(1, sign * 40000))[1], sign > 0 ? 32767 : -32768);
    for (int sample = 0; sample < 10; ++sample) EXPECT_EQ(gyro.sample({})[1], 0);
  }
}

TEST(GyroCounts, NonFiniteRateThrowsAndChangesNothing) {
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    GyroCounts gyro;
    gyro.sample(on_axis(0, 0.4));
    EXPECT_THROW(gyro.sample({0.4 / GyroCounts::kPerRadS, 0, bad}), std::invalid_argument);
    EXPECT_EQ(gyro.sample(on_axis(0, 0.4))[0], 1);
    EXPECT_EQ(gyro.sample({})[0], 0);
  }
}
}  // namespace
