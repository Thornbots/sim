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

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "sim/detector_stats.hpp"

namespace
{
using nlohmann::json;
constexpr int kDraws = 200000;

// The layout `score_v6.py set --json` writes for two thresholds.
json scores()
{
  return json::parse(R"({
    "0.25": {"recall": 0.97, "precision": 0.9, "klass": 0.9, "images": 100, "false": 50,
             "by_metres": [], "corner_px": null},
    "0.35": {"recall": 0.9, "precision": 0.98, "klass": 0.8, "images": 100, "false": 20,
             "by_metres": [{"metres": [0, 3], "labels": 10, "recall": 0.95, "klass": 1.0},
                           {"metres": [3, 5], "labels": 0, "recall": 0.0, "klass": 0.0},
                           {"metres": [5, 1000000000.0], "labels": 10, "recall": 0.5, "klass": 0.6}],
             "corner_px": [0.5, 1.5]}})");
}

struct Rates
{
  double found = 0.0, right = 0.0;
  std::map<int, int> classes;
  std::vector<double> errors;
};

Rates sample(const sim::DetectorStats & stats, double range, int class_id)
{
  std::mt19937_64 rng(1);
  Rates out;
  for (int i = 0; i < kDraws; ++i) {
    const auto draw = sim::draw_detection(stats, range, class_id, rng);
    out.found += draw.found;
    out.right += draw.class_id == class_id;
    ++out.classes[draw.class_id];
    out.errors.push_back(draw.corner_px[i % 4].norm());
  }
  out.found /= kDraws;
  out.right /= kDraws;
  std::sort(out.errors.begin(), out.errors.end());
  return out;
}
}  // namespace

TEST(DetectorStats, DrawsMatchTheScoresOfEachRange)
{
  const auto stats = sim::parse_detector_stats(scores(), 0.35);
  const auto near = sample(stats, 2.0, 6), unmeasured = sample(stats, 4.0, 6),
    far = sample(stats, 9.0, 6);
  EXPECT_NEAR(near.found, 0.95, 0.005);
  EXPECT_DOUBLE_EQ(near.right, 1.0);
  EXPECT_NEAR(unmeasured.found, 0.9, 0.005);
  EXPECT_NEAR(unmeasured.right, 0.8, 0.005);
  EXPECT_NEAR(far.found, 0.5, 0.005);
  EXPECT_NEAR(far.right, 0.6, 0.005);
}

TEST(DetectorStats, AMisreadNumberKeepsTheTeam)
{
  const auto stats = sim::parse_detector_stats(scores(), 0.35);
  for (const int first : {0, 4}) {
    const auto rates = sample(stats, 9.0, first + 2);
    ASSERT_EQ(rates.classes.size(), 4u);
    EXPECT_EQ(rates.classes.begin()->first, first);
    EXPECT_EQ(rates.classes.rbegin()->first, first + 3);
  }
}

TEST(DetectorStats, CornerErrorsHaveTheMeasuredMedianAnd90Percent)
{
  const auto errors = sample(sim::parse_detector_stats(scores(), 0.35), 2.0, 6).errors;
  EXPECT_NEAR(errors[kDraws / 2], 0.5, 0.01);
  EXPECT_NEAR(errors[kDraws * 9 / 10], 1.5, 0.03);
}

TEST(DetectorStats, CornerErrorsCanComeFromAMean)
{
  auto s = scores().at("0.35");
  s.erase("corner_px");
  s["corner_px_mean"] = 0.8;
  const auto errors = sample(sim::parse_detector_stats(s, 0.35), 2.0, 6).errors;
  double sum = 0.0;
  for (const double e : errors) {sum += e;}
  EXPECT_NEAR(sum / kDraws, 0.8, 0.01);
}

TEST(DetectorStats, FalseDetectionsComeAtTheMeasuredRateInsideTheView)
{
  const auto stats = sim::parse_detector_stats(scores(), 0.35);
  std::mt19937_64 rng(1);
  int seen = 0;
  for (int i = 0; i < kDraws; ++i) {
    for (const auto & f : sim::draw_false_detections(stats, rng)) {
      ++seen;
      const auto p = sim::false_position(f, 1.2, 0.8);
      EXPECT_LE(std::abs(std::atan2(p.y(), p.x())), 0.6 + 1e-9);
      EXPECT_LE(std::abs(std::atan2(p.z(), p.x())), 0.4 + 1e-9);
      EXPECT_NEAR(p.norm(), f.range_m, 1e-9);
      EXPECT_TRUE(f.class_id >= 0 && f.class_id < sim::kDetectorClasses);
    }
  }
  EXPECT_NEAR(static_cast<double>(seen) / kDraws, 0.2, 0.005);
}

TEST(DetectorStats, PicksTheThresholdAndRejectsBadFiles)
{
  EXPECT_DOUBLE_EQ(sim::parse_detector_stats(scores(), 0.25).recall, 0.97);
  EXPECT_DOUBLE_EQ(sim::parse_detector_stats(scores(), 0.25).corner_scale_px, 0.0);
  EXPECT_THROW(sim::parse_detector_stats(scores(), 0.5), std::invalid_argument);
  auto bad = scores();
  bad["0.35"]["recall"] = 95;
  EXPECT_THROW(sim::parse_detector_stats(bad, 0.35), std::invalid_argument);
  EXPECT_THROW(sim::load_detector_stats("/nonexistent/stats.json", 0.35), std::invalid_argument);
}

TEST(DetectorStats, EveryFileInDetectorsLoadsAt035)
{
  int files = 0;
  for (const auto & entry :
    std::filesystem::directory_iterator(std::string(SIM_SOURCE_DIR) + "/detectors"))
  {
    const auto stats = sim::load_detector_stats(entry.path().string(), 0.35);
    EXPECT_GT(stats.recall, 0.5) << entry.path();
    EXPECT_GT(stats.corner_scale_px, 0.0) << entry.path();
    ++files;
  }
  EXPECT_GE(files, 1);
}
