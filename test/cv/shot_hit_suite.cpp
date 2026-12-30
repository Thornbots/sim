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

#include "sim/cv_suite_options.hpp"
#include "sim/process.hpp"
#include "sim/shot_floors_data.hpp"
#include "sim/suite_timing.hpp"
#include "shot_sampler.hpp"
#include <algorithm>
#include <gtest/gtest.h>
namespace timing = sim::suite_timing;

int expected_shots(uint32_t start_ms, uint32_t stop_ms, bool gating,
                   const std::vector<uint32_t> &crossings) {
  subsystems::LauncherHeat heat;
  heat.reset(start_ms - start_ms % RefereeLauncher::kTickMs);
  uint32_t next_ms = start_ms;
  int shots = 0;
  const auto opportunity = [&](uint32_t ms) {
    heat.cool(ms, RefereeLauncher::kCoolingPerSecond);
    if (heat.canCharge(RefereeLauncher::kHeatLimit, RefereeLauncher::kHeatPerShot) &&
        ms >= next_ms) {
      heat.charge(RefereeLauncher::kHeatPerShot);
      next_ms = ms + subsystems::kSentryShotIntervalMs;
      ++shots;
    }
  };
  if (gating) {
    for (const auto ms : crossings)
      if (ms >= start_ms && ms < stop_ms)
        opportunity(ms);
  } else {
    for (uint32_t ms = start_ms; ms < stop_ms; ms = std::max(ms + 1, next_ms))
      opportunity(ms);
  }
  return shots;
}

class ShotEnvironment : public testing::Environment {
public:
  std::shared_ptr<sim::SimTimeNode> control;
  std::shared_ptr<ShotSampler> sampler;
  std::unique_ptr<sim::LaunchTree> launch;
  std::vector<std::string> nodes{"sim_clock",          "target_driver",
                                 "shooter_driver",     "point_shooter",
                                 "target_state_truth", "mcb_aim_standin", "target_manager"};
  std::string error;
  void SetUp() override {
    try {
      for (const auto &f : {"shots.jsonl", "panel_hits.jsonl", "scores.jsonl"})
        cb::truncate(cb::options.log_dir + "/" + f);
      timing::Phase phase("bringup");
      if (!cb::options.external)
        launch = std::make_unique<sim::LaunchTree>(
            std::vector<std::string>{
                "ros2", "launch", "sim", "shot_hit.launch.py",
                "run_tests:=false", "arm_per_case:=true",
                "real_time_factor:=" + cb::options.rtf,
                "spin_mode:=" + cb::options.spin_mode,
                "headless:=" +
                    std::string(cb::options.headless ? "true" : "false"),
                "shooter_speed:=" + cb::number(cb::options.shooter)},
            cb::options.log_dir + "/stack.log");
      if (!cb::options.headless)
        nodes.push_back("rviz2");
      control = std::make_shared<sim::SimTimeNode>("shot_hit_stack");
      sampler = std::make_shared<ShotSampler>();
      sampler->wait_until([&]() { return !sampler->truth.empty(); }, 60,
                        "/target/ground_truth_odom publishing");
      sampler->wait_until([&]() { return sampler->nodes_up(nodes); }, 15,
                        "stack nodes up");
      sampler->check_nodes(nodes);
    } catch (const std::exception &e) {
      error = e.what();
    }
  }
  void TearDown() override {
    timing::Phase phase("teardown");
    if (launch)
      launch->stop();
    sampler.reset();
    control.reset();
  }
};
ShotEnvironment *environment = nullptr;
class ShotSuite : public testing::TestWithParam<cb::Cell> {};
TEST_P(ShotSuite, ShotHit) {
  ASSERT_TRUE(environment->error.empty()) << environment->error;
  // After SIGINT every remaining cell fails at once, so TearDown stops the stack
  // within the launch's SIGINT window.
  ASSERT_TRUE(rclcpp::ok()) << "interrupted: ROS shut down";
  auto c = GetParam();
  timing::Case timing_case("test_shot_hit[" + c.layout + "-" +
                           (c.speed == 0
                                ? std::string("stationary")
                                : "speed" + cb::python_float(c.speed)) +
                           "]");
  double duration = cb::options.duration ? cb::options.duration : 30;
  std::string label =
      c.layout +
      (c.speed == 0 ? " stationary"
                    : " " + cb::python_float(c.speed) + " m/s") +
      ", spin=";
  std::ostringstream formatted;
  formatted << std::fixed << std::setprecision(2) << c.spin;
  label += formatted.str() + " Hz, " + cb::options.path + " path";
  if (cb::options.shooter > 0)
    label += ", shooter " + cb::python_float(cb::options.shooter) + " m/s";
  std::cout << "\n=== " << label << " ===\n";
  // Nothing spins the sampler from the last cell's window to the settle below, so the
  // clock holds: no step in between may wait for sim time.
  const auto s = environment->sampler;
  {
    timing::Phase phase("reset");
    auto params = cb::path_params(cb::options.path);
    params.push_back(rclcpp::Parameter("target_speed", c.speed));
    params.push_back(rclcpp::Parameter("spin_hz", c.spin));
    params.push_back(rclcpp::Parameter("yaw_offset", c.yaw * cb::kPi / 180));
    environment->control->set_params("target_driver", params);
    environment->control->set_params(
        "target_state_truth",
        {rclcpp::Parameter("panel_stagger_m", c.stagger),
         rclcpp::Parameter("model_yaw_jitter_rad", cb::options.model_yaw_jitter_rad)});
    std::cout << "[stack] target set to speed=" << cb::python_float(c.speed)
              << " m/s, spin=" << std::fixed << std::setprecision(2) << c.spin
              << " Hz, panel stagger=" << std::setprecision(3) << c.stagger
              << " m, " << cb::options.path << " path\n";
    s->reset(c.stagger);
  }
  timing::set_sim_clock([s]() { return s->now_s(); });
  // The clock holds the sampler node. Every exit from this body (a failed ASSERT after
  // an interrupt included) must drop it, or the node is destroyed in static
  // destruction against Fast DDS's singleton and the process hangs or aborts.
  struct SimClockGuard {
    ~SimClockGuard() { timing::set_sim_clock({}); }
  } sim_clock_guard;
  {
    timing::Phase phase("settle");
    s->spin_for(3);
  }
  const auto speed_rad_s = static_cast<float>(2 * cb::kPi * std::abs(c.spin));
  const std::string &mode = cb::options.spin_mode;
  const bool gating = (mode == "shotgating" && speed_rad_s > 1e-6f) ||
                      (mode == "firmware" && speed_rad_s > aim::AimTuning{}.shot_gating_rad_s);
  const auto start_ms = static_cast<uint32_t>(std::ceil(s->now_s() * 10) + 1) * 100;
  const auto stop_ms = start_ms + static_cast<uint32_t>(std::lround(duration * 1000));
  s->score_window(start_ms, stop_ms, gating);
  s->set_params("mcb_aim_standin", {rclcpp::Parameter(
      "fire_window_ms", std::vector<int64_t>{start_ms, stop_ms})});
  {
    timing::Phase phase("scored");
    ASSERT_TRUE(s->wait_until([&]() { return s->now_s() >= stop_ms / 1000. + 0.5; },
                              3 * duration + 5, "the end of the firing and flight window"));
  }
  s->check_nodes(environment->nodes);
  timing::set_sim_clock({});
  int dropped = s->finish();
  EXPECT_EQ(s->launcher_violations, 0) << "the stand-in exceeded a launcher limit";
  cb::Json details = {{"speed", c.speed},
                      {"spin_hz", cb::rounded(c.spin, 3)},
                      {"panel_stagger_m", c.stagger},
                      {"target_path", cb::options.path},
                      {"shooter_speed", cb::options.shooter},
                      {"target_yaw_deg", c.yaw},
                      {"model_yaw_jitter_rad", cb::options.model_yaw_jitter_rad},
                      {"panel_switch_margin_rad",
                       cb::options.panel_switch_margin_rad
                           ? cb::Json(*cb::options.panel_switch_margin_rad)
                           : cb::Json(nullptr)}};
  for (const auto &r : s->records) {
    auto record = details;
    record.update(r);
    cb::append_json(cb::options.log_dir + "/shots.jsonl", record);
  }
  auto table = s->panel_hits();
  auto panels = details;
  panels.update({{"panels", {"front", "left", "back", "right"}},
                 {"hits_per_rotation", table}});
  cb::append_json(cb::options.log_dir + "/panel_hits.jsonl", panels);
  const double expected = expected_shots(start_ms, stop_ms, gating, s->crossings);
  ASSERT_GT(expected, 0) << "no firing opportunities in " << label;
  const double hit_rate = s->fired ? static_cast<double>(s->hits) / s->fired : 0;
  const double hits_per_opportunity = std::min(1., s->hits / expected);
  const double total = .5 * (hit_rate + hits_per_opportunity);
  const double keep_up = s->fired / expected;
  auto summary = details;
  summary.update({{"cell", c.name},
                   {"score", cb::rounded(total, 4)},
                   {"hits", s->hits},
                   {"shots", s->fired},
                   {"keep_up", cb::rounded(keep_up, 4)},
                   {"expected_shots", static_cast<int>(expected)},
                   {"launcher_violations", s->launcher_violations},
                   {"firing", gating ? "crossing" : "chase"},
                   {"aim_yaw_total_variation_rad", cb::rounded(s->aim_yaw_tv, 6)},
                   {"aim_pitch_total_variation_rad", cb::rounded(s->aim_pitch_tv, 6)},
                   {"scored_aim_samples", s->scored_aims},
                   {"lost_truth_samples", s->lost_truth},
                   {"selected_panel_flips", s->panel_flips}});
  cb::append_json(cb::options.log_dir + "/scores.jsonl", summary);
  // Python's {x:5.1%}: the percent sign sits inside the width.
  const auto percent = [](double fraction) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(1) << 100 * fraction << "%";
    return text.str();
  };
  std::cout << std::left << std::setw(30) << label
            << " | score=" << std::right << std::setw(5) << percent(total)
            << " | shots=" << std::setw(4) << s->fired << "/"
            << static_cast<int>(expected) << " (" << std::setw(5)
            << percent(keep_up) << ") | hits=" << std::setw(4) << s->hits
            << " (" << std::fixed << std::setprecision(1) << std::setw(5)
            << (s->fired ? 100 * hit_rate : NAN) << "% of fired, "
            << std::setw(5) << percent(s->hits / expected)
            << " of expected) | miss mean=" << std::setprecision(3)
            << std::setw(6)
            << (s->misses.empty()
                    ? NAN
                    : std::accumulate(s->misses.begin(), s->misses.end(), 0.) /
                          s->misses.size())
            << " m | dropped=" << dropped << " | lost truth=" << s->lost_truth << '\n';
  std::vector<cb::Json> missed;
  for (const auto &r : s->records)
    if (!r["hit"].get<bool>())
      missed.push_back(r);
  if (!missed.empty()) {
    auto mean = [&](const std::string &key) {
      double sum = 0;
      for (const auto &r : missed)
        sum += r[key].get<double>();
      return sum / missed.size();
    };
    int no_facing = 0;
    for (const auto &r : missed)
      no_facing += !r["any_panel_facing"].get<bool>();
    std::cout << std::string(30, ' ') << " | misses: panel right "
              << std::showpos << mean("panel_right_of_shot_m") << " m, above "
              << mean("panel_above_shot_m") << " m, ahead "
              << mean("panel_ahead_of_shot_m") << std::noshowpos
              << " m of the shot; " << std::setprecision(0)
              << 100. * no_facing / missed.size() << "% with no panel facing\n";
  }
  if (!table.empty()) {
    std::cout << std::string(30, ' ') << " | panel hits over " << table.size()
              << " rotations: ";
    std::array<std::string, 4> names{{"front", "left", "back", "right"}};
    for (int k = 0; k < 4; ++k) {
      int n = 0;
      for (const auto &row : table)
        n += row[k].get<int>();
      std::cout << (k ? ", " : "") << names[k] << " " << n << " ("
                << std::setprecision(2) << static_cast<double>(n) / table.size() << "/rot)";
    }
    std::cout << '\n';
  }
  double floor = c.speed == 0 ? .5 : .25;
  auto found = cb::FLOORS.find(c.name);
  if (found != cb::FLOORS.end())
    floor = found->second;
  else
    std::cout << c.name << ": no measured floor yet, using "
              << (c.speed == 0 ? "STATIONARY_MIN_HIT_RATE"
                               : "MOVING_MIN_HIT_RATE")
              << '\n';
  ASSERT_GT(s->fired, 0) << "no shots observed in " << label;
  EXPECT_GE(total, floor) << c.name << ": score below floor";
}
INSTANTIATE_TEST_SUITE_P(Cells, ShotSuite, testing::ValuesIn(cb::cells(false)),
                         [](const auto &info) {
                           return cb::gtest_name(info.param.name);
                         });
int main(int argc, char **argv) {
  sim::die_with_parent();
  if (argc == 2 && std::string(argv[1]) == "--print-launch-constants") {
    std::cout << cb::Json{{"MUZZLE_SPEED", cb::kMuzzleSpeed},
                          {"POINT_SHOOTER", {0., 0., .4}},
                          {"SHOOTER_HALF_WIDTH", 1.},
                          {"TEST_PROGRESS_HZ", 40}}
                     .dump()
              << '\n';
    return 0;
  }
  cb::options.stage = "shot_hit";
  cb::parse_options(argc, argv);
  if (!cb::options.headless) {
    const auto error = sim::display_error();
    if (!error.empty()) {
      cb::options.headless = true;
      std::cout << error
                << ": no gz or rviz2 windows. Watch in Foxglove on port 8765 "
                   "(foxglove.launch.py)."
                << std::endl;
    }
  }
  testing::InitGoogleTest(&argc, argv);
  if (cb::options.fail_fast)
    testing::GTEST_FLAG(fail_fast) = true;
  rclcpp::init(0, nullptr);
  const auto begin = std::chrono::steady_clock::now();
  int result = 1;
  {
    timing::Suite suite("test_shot_hit");
    environment = new ShotEnvironment;
    testing::AddGlobalTestEnvironment(environment);
    result = RUN_ALL_TESTS();
  }
  std::cout << "\n============================= suite timing "
               "==============================\n";
  for (const auto &line : timing::report())
    std::cout << line << std::endl;
  const auto *unit = testing::UnitTest::GetInstance();
  std::cout << "=== " << unit->successful_test_count() << " passed";
  if (unit->failed_test_count())
    std::cout << ", " << unit->failed_test_count() << " failed";
  std::cout << " in " << std::fixed << std::setprecision(2)
            << std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                             begin)
                   .count()
            << "s ===" << std::endl;
  rclcpp::shutdown();
  return result;
}
