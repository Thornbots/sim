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
// Physical chamber-exit stamps, independent of whether a shot could be adjudicated.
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
// A lost target is cleared after 0.55 s at most (confidence_decay_tau_s 0.60 down to
// clear_confidence 0.40; the tracker drops it at about 0.5 s). A round asked for by then
// leaves the chamber within 0.25 s. The MCB's own 0.6 s receipt timeout backs this up, so
// the cell sees a lost clear only when that fails too.
constexpr double kMaxFiringAfterLossS = .80;
// Why a disappearance cell fails; empty if firing started before the loss and stopped after it.
// The hidden target stays in place, so shots that go on would still hit.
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
  // Fixed-stack Mac mini runs reached cell p95 0.107 m, max within 3 mm of
  // p95: scan odometry drifts uncorrected while parked (docs/ROADMAP.md
  // T39). 0.15/0.20 m leave that margin and still fail 0.4 m bring-up errors.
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
// Per-segment medians of what the scorer records for each hop of the hit path.
struct Hops {
  std::vector<double> tracker_m, head_deg, gimbal_deg;
};
inline Hops measured_hops(const std::vector<cv_bench::Json> &route_records,
                          const std::string &segment,
                          const std::vector<cv_bench::Json> &shots) {
  Hops hops;
  for (const auto &r : shots) {
    // Match shots only, and absent when the breakdown could not be made ("none").
    const auto breakdown = r.value("miss_breakdown", cv_bench::Json(nullptr));
    if (breakdown.is_object() && breakdown.contains("tracker"))
      hops.tracker_m.push_back(std::hypot(breakdown["tracker"][0].get<double>(),
                                          breakdown["tracker"][1].get<double>()));
    // Hosted backend only: it alone publishes ~/gimbal_setpoint.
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
// Hops a null diagnosis says nothing about, because no shot carried their measurement.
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
} // namespace sim::e2e
#endif
