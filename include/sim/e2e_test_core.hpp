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

#ifndef SIM__E2E_TEST_CORE_HPP_
#define SIM__E2E_TEST_CORE_HPP_
#include "sim/cv_bench.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>
namespace sim::e2e {
inline cv_bench::Json lifecycle_metrics(const std::vector<double> &shots,
                                      double window_start,
                                      std::optional<double> disappears) {
  cv_bench::Json first = nullptr, last = nullptr;
  size_t count = 0, after = 0;
  for (double t : shots) {
    if (t < window_start) continue;
    ++count;
    const double delay = t - window_start;
    if (first.is_null() || delay < first.get<double>()) first = delay;
    if (disappears && t >= *disappears) {
      ++after;
      if (last.is_null() || t - *disappears > last.get<double>()) last = t - *disappears;
    }
  }
  return {{"window_start_s", window_start},
          {"target_disappears_s", disappears ? cv_bench::Json(*disappears) : cv_bench::Json(nullptr)},
          {"time_to_first_shot_s", first}, {"shots_fired", count},
          {"shots_after_disappearance", disappears ? cv_bench::Json(after) : cv_bench::Json(nullptr)},
          {"last_shot_after_disappearance_s", last}};
}
// The tracked target clears within 0.55 s (confidence decay), and a round already asked for
// leaves within 0.25 s.
constexpr double kMaxFiringAfterLossS = .80;
inline std::string disappearance_failure(const cv_bench::Json &lifecycle) {
  if (lifecycle.at("shots_fired") == lifecycle.at("shots_after_disappearance"))
    return "no shot before the target disappeared";
  const auto &last = lifecycle.at("last_shot_after_disappearance_s");
  if (!last.is_null() && last.get<double>() > kMaxFiringAfterLossS)
    return "still firing " + std::to_string(last.get<double>()) +
           " s after the target disappeared";
  return "";
}
inline cv_bench::Json localization_accuracy(
    const std::vector<cv_bench::Json> &records) {
  std::vector<double> errors;
  for (const auto &record : records) {
    const auto error = record.value("localization_error_m", cv_bench::Json(nullptr));
    if (error.is_number() && std::isfinite(error.get<double>()) && error.get<double>() >= 0)
      errors.push_back(error.get<double>());
  }
  const double coverage = records.empty() ? 0. : static_cast<double>(errors.size()) / records.size();
  const double p95 = cv_bench::percentile(errors, 95);
  const double maximum = errors.empty() ? std::numeric_limits<double>::infinity()
                                        : *std::max_element(errors.begin(), errors.end());
  // The limits clear parked scan-odometry drift (docs/ROBOT_TESTS.md T39) and still fail a
  // 0.4 m bring-up error.
  return {{"samples", records.size()}, {"available", errors.size()},
          {"coverage", coverage}, {"p95_m", p95}, {"max_m", maximum},
          {"passed", coverage >= .95 && p95 <= .15 && maximum <= .20}};
}
inline void score_window(double seconds, const std::function<double()> &sim_now,
                         const std::function<double()> &wall_now,
                         const std::function<void()> &spin_once,
                         double stall_wall_s = 5) {
  double start = sim_now(), previous = start, last_progress = wall_now();
  while (sim_now() - start < seconds) {
    spin_once();
    double now = sim_now(), wall = wall_now();
    if (now < previous - 1e-6)
      throw std::runtime_error("E2E clock moved backwards during scoring");
    if (now > previous)
      last_progress = wall;
    if (wall - last_progress > stall_wall_s)
      throw std::runtime_error("E2E clock stalled for " +
                               std::to_string(static_cast<int>(stall_wall_s)) +
                               " wall seconds");
    previous = now;
  }
}
struct Hops {
  std::vector<double> tracker_m, head_deg, gimbal_deg;
};
inline Hops measured_hops(const std::vector<cv_bench::Json> &route_records,
                          const std::string &segment,
                          const std::vector<cv_bench::Json> &shots) {
  Hops hops;
  for (const auto &r : shots) {
    const auto breakdown = r.value("miss_breakdown", cv_bench::Json(nullptr));
    if (breakdown.is_object() && breakdown.contains("tracker"))
      hops.tracker_m.push_back(std::hypot(breakdown["tracker"][0].get<double>(),
                                          breakdown["tracker"][1].get<double>()));
    // Only the hosted backend publishes ~/gimbal_setpoint.
    if (r.contains("gimbal_yaw_error_deg") && r.contains("gimbal_pitch_error_deg"))
      hops.gimbal_deg.push_back(std::hypot(r["gimbal_yaw_error_deg"].get<double>(),
                                           r["gimbal_pitch_error_deg"].get<double>()));
  }
  for (const auto &r : route_records)
    if (r.value("segment", std::string()) == segment &&
        r.contains("head_tf_error_deg") && !r["head_tf_error_deg"].is_null())
      hops.head_deg.push_back(r["head_tf_error_deg"]);
  return hops;
}
inline cv_bench::Json
diagnosis(const std::vector<cv_bench::Json> &route_records,
          const std::string &segment,
          const std::vector<cv_bench::Json> &shots) {
  if (shots.empty())
    return "target_tracker/MCB aim planner: no firmware shots during this "
           "segment";
  const auto hops = measured_hops(route_records, segment, shots);
  if (!hops.tracker_m.empty() && cv_bench::percentile(hops.tracker_m, 50) > .10)
    return "target_tracker: median tracked panel error exceeds 0.10 m";
  if (!hops.head_deg.empty() && cv_bench::percentile(hops.head_deg, 95) > 1)
    return "pose/TF stamps: head_pitch p95 attitude error exceeds 1 degree";
  if (!hops.gimbal_deg.empty() && cv_bench::percentile(hops.gimbal_deg, 50) > 1)
    return "MCB/gimbal: median error off the setpoint exceeds 1 degree";
  return nullptr;
}
inline cv_bench::Json unmeasured_hops(const std::vector<cv_bench::Json> &route_records,
                                      const std::string &segment,
                                      const std::vector<cv_bench::Json> &shots) {
  const auto hops = measured_hops(route_records, segment, shots);
  auto out = cv_bench::Json::array();
  if (hops.tracker_m.empty()) out.push_back("tracker");
  if (hops.head_deg.empty()) out.push_back("head TF");
  if (hops.gimbal_deg.empty()) out.push_back("gimbal");
  return out;
}
}
#endif
