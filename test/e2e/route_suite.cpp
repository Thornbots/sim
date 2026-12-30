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

// thornbots_nav's route, fixed or planned by Nav2, driven by the firmware over two games
// (README "Field route").

#include "sim/cv_suite_options.hpp"
#include "sim/e2e_harness.hpp"
#include "sim/field.hpp"
#include "sim/field_clearance.hpp"
#include "sim/gazebo_helpers.hpp"
#include "sim/planned_goals.hpp"
#include "sim/process.hpp"
#include "sim/push_check.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <signal.h>

#include <fstream>
#include <iterator>

namespace cb = sim::cv_bench;
namespace ee = sim::e2e;
using Point = Eigen::Vector2d;

namespace
{
std::string_view team = "blue";
int chassis_power = 80;
bool nav2 = false;
bool carry_only = false;
// A fault the checks must catch: nan, stale-carry, stale-start or sparse (README "Field route").
std::string_view inject;

constexpr double kSample = 0.05;
constexpr double kLegTimeout = 120.0;
// The relay's proposed held-position p95 gate: how far truth may sit past a tolerance.
constexpr double kEstimateAllowance = 0.35;
// Drift allowed from home before a game; runs stay within 14 mm.
constexpr double kHoldDrift = 0.05;
// Without a planner it drives to its last checked goal for fallback_delay_s (1 s) and at most
// two 0.1 s ticks more, at 1.7 m/s, then brakes and spins at the hold.
constexpr double kStopDistance = 2.2, kStopTime = 4.0, kHoldRadius = 0.3;

// From a push until it drives, and as a game starts. 1 deg of heading error shifts a wall 5 m
// away by 87 mm, about AMCL's 80 mm sigma_hit; good runs reached 0.5 deg. The relay corrects
// errors past 0.10 m, so 0.15 m means localization is wrong; good runs reached 0.09 m.
constexpr double kPushHeading = M_PI / 180, kPushMapError = 0.15;
// Transforms older than three periods of their slowest publisher are stale: the heading's come
// with each 90 Hz POSE, map->root's with the EKF's 34 ms steps. AMCL dates map->nav_odom
// ahead, so that link is timed from its last new stamp instead, one per 11.2 Hz scan.
constexpr double kHeadingAge = 3 / 90.0, kMapAge = 3 * 0.034, kAmclAge = 3 / 11.2;
// Still when a push reads the pose to keep: a push then hides under 0.1 deg and 2 mm of motion
// in the 20 ms since that pose.
constexpr double kStillRate = 5 * M_PI / 180, kStillSpeed = 0.1;
constexpr double kStillTime = 0.5, kStillTimeout = 5.0;
constexpr double kLevel = 2 * M_PI / 180;

double yaw_of(const Eigen::Matrix4d & T) {return std::atan2(T(1, 0), T(0, 0));}
double tilt_of(const Eigen::Matrix4d & T) {return std::acos(std::clamp(T(2, 2), -1.0, 1.0));}

struct Route
{
  std::vector<Point> points;
  std::vector<double> tolerance;
};

Route load_route(bool blue)
{
  const auto yaml = YAML::LoadFile(
    ament_index_cpp::get_package_share_directory("thornbots_nav") + "/config/route.yaml")
    ["waypoint_nav"]["ros__parameters"];
  const auto x = yaml["waypoints_x"].as<std::vector<double>>();
  const auto y = yaml["waypoints_y"].as<std::vector<double>>();
  Route out;
  out.tolerance = yaml["tolerances_m"].as<std::vector<double>>();
  for (size_t i = 0; i < x.size(); ++i) {out.points.push_back({blue ? -x[i] : x[i], y[i]});}
  return out;
}

class RouteRun
{
public:
  RouteRun()
  : share_(ament_index_cpp::get_package_share_directory("sim")),
    route_(load_route(team == "blue")),
    field_(share_),
    trace_(cb::options.log_dir + "/route_trace.jsonl")
  {
    field_.add_planning_map(
      ament_index_cpp::get_package_share_directory("sentry_localization") +
      "/map/planning_map.yaml", std::string(team));
    control_ = std::make_shared<sim::SimTimeNode>("route_stack");
    scorer_ = std::make_shared<ee::Scorer>("mcb_parked", cb::options.log_dir + "/shots.jsonl");
    goals_ = control_->create_subscription<geometry_msgs::msg::PointStamped>(
      "/dji_serial_bridge/nav_goal", 10,
      [this](const geometry_msgs::msg::PointStamped & m) {
        const Point p(m.point.x, m.point.y);
        if (armed_at_ && (sent_goals_.empty() || p != goal_xy_)) {
          const auto now = std::chrono::system_clock::now().time_since_epoch();
          sent_goals_.push_back({std::chrono::duration<double>(now).count(), p, position_});
        }
        goal_xy_ = p;
        for (size_t i = 0; i < route_.points.size(); ++i) {
          if ((p - route_.points[i]).norm() < 1e-3) {
            goal_ = static_cast<int>(i);
            return;
          }
        }
        goal_ = -2;
        // Nav2 picks its own corners; nav2_breaks() checks those.
        if (!nav2) {++route_breaks_;}
      });
    odom_ = control_->create_subscription<nav_msgs::msg::Odometry>(
      "/mcb/navigation_odom", 10,
      [this](const nav_msgs::msg::Odometry & m) {
        estimates_.push_back(
          {ee::Scorer::stamp_s(m.header.stamp),
            {m.pose.pose.position.x, m.pose.pose.position.y}});
        while (estimates_.size() > 200) {estimates_.pop_front();}
      });
  }

  ~RouteRun()
  {
    if (scorer_) {scorer_->stop_truth_subscriptions();}
    if (launch_) {
      launch_->stop(75.0);
      EXPECT_TRUE(launch_->clean()) << "stack shutdown needed SIGKILL";
      // tools/suite_summary.py excuses slow node shutdown only after this line.
      if (launch_->clean()) {std::cout << "E2E stack process group reaped" << std::endl;}
    }
  }

  void start()
  {
    std::vector<std::string> command{
      "ros2", "launch", "sim", "e2e.launch.py", "run_tests:=false", "stage:=mcb_route",
      "route_team:=" + std::string(team), std::string("nav_planner:=") + (nav2 ? "nav2" : "fixed"),
      "backend:=" + cb::options.backend,
      std::string("headless:=") + (cb::options.headless ? "true" : "false"),
      "target_speed:=0.0", "target_spin_hz:=0.0", "real_time_factor:=" + cb::options.rtf,
      "harness_chain:=true", "epoch_readiness_extra:=/sim/e2e/harness_ready"};
    command.insert(command.end(), cb::options.stack_args.begin(), cb::options.stack_args.end());
    launch_ = std::make_unique<sim::LaunchTree>(command, cb::options.log_dir + "/stack.log");
    scorer_->stack_alive = [this] {return launch_->alive();};
    const double wall = cb::options.backend == "renode" ? 1500 : 180;
    const auto wait = [&](const std::function<bool()> & done, const std::string & what) {
        if (!scorer_->wait_until(
            [&] {
              if (!launch_->alive()) {
                throw std::runtime_error("stack exited during bring-up; see stack.log");
              }
              return done();
            }, wall, what))
        {
          throw std::runtime_error("bring-up failed: " + what + "; see stack.log");
        }
      };
    const std::vector<std::string> nodes{
      "waypoint_nav", "mcb_emulator", "dji_serial_bridge", "mcb_relay", "lockstep_coordinator"};
    wait([&] {return scorer_->histories.at("sentry")->newest().has_value();}, "sentry in gz");
    wait([&] {return scorer_->nodes_up(nodes);}, "stack nodes");
    scorer_->run_to(10.0);
    wait(
      [&] {return scorer_->tf.canTransform("map", "root", tf2::TimePointZero);},
      "map->root");
    scorer_->align(1.0);
    control_->set_params(
      "mcb_emulator",
      {rclcpp::Parameter("chassis_power_limit", chassis_power),
        rclcpp::Parameter("auto_fire", false)});
    run_for(1.0);
    started_ = {scorer_->tick_s(), std::chrono::steady_clock::now()};
  }

  void referee(const std::string & name, int value)
  {
    control_->set_params("mcb_emulator", {rclcpp::Parameter(name, value)});
  }

  void drive(const std::string & mode)
  {
    finish_push();
    control_->set_params("mcb_emulator", {rclcpp::Parameter("drive", mode)});
  }

  void phase(const std::string & name)
  {
    phase_ = name;
    std::cout << "--- " << team << " " << name << " at t=" << scorer_->tick_s() << std::endl;
  }

  void run_for(double seconds)
  {
    const double end = scorer_->tick_s() + seconds;
    while (scorer_->tick_s() < end - 1e-6) {sample();}
  }

  // Runs until `done`; false after kLegTimeout sim seconds.
  bool run_until(const std::function<bool()> & done, double timeout = kLegTimeout)
  {
    const double end = scorer_->tick_s() + timeout;
    while (!done()) {
      if (scorer_->tick_s() >= end) {return false;}
      sample();
    }
    return true;
  }

  bool settled_at(int index)
  {
    return goal_ == index && speed_ < 0.1 &&
           (position_ - route_.points[index]).norm() <= route_.tolerance[index];
  }

  // Drives to the route end `index` and reports whether the robot came to rest inside it.
  void expect_settles(int index)
  {
    double since = -1;
    const double begin = scorer_->tick_s();
    const bool ok = run_until(
      [&] {
        if (!settled_at(index)) {since = -1;} else if (since < 0) {since = scorer_->tick_s();}
        return since >= 0 && scorer_->tick_s() - since >= 1.0;
      });
    EXPECT_TRUE(ok) << team << " " << phase_ << ": did not settle at waypoint " << index
                    << "; goal " << goal_ << ", truth (" << position_.x() << ", "
                    << position_.y() << ")";
    trips_.push_back(
      {{"phase", phase_}, {"arrived", ok},
        {"seconds", ok ? cb::Json(since - begin) : cb::Json(nullptr)}});
  }

  // The goal now lies nearer the route's start than the robot does, along the doorway.
  bool turned_back() const
  {
    const double home = route_.points[0].x();
    return nav2 ?
           std::abs(goal_xy_.x() - home) < std::abs(position_.x() - home) - 0.1 :
           goal_ == 1;
  }

  // Pushed home by hand, so the odometry pods measure the whole move.
  void push_home(const std::vector<int> & via)
  {
    std::vector<Point> points;
    for (int index : via) {points.push_back(route_.points[index]);}
    push(points);
  }

  // The launch does not restart it here, unlike the robot's.
  void kill_planner()
  {
    holds_before_kill_ = holds();
    route_breaks_ = nav2_breaks();  // expect_stops() checks the goals after the kill
    // Only in this stack's process group; capture() throws if there is none.
    std::istringstream found(sim::capture(
        {"pgrep", "-g", std::to_string(launch_->pid()), "-f",
          "lib/thornbots_nav/nav2_planner_host"}));
    const std::vector<pid_t> pids{std::istream_iterator<pid_t>(found), {}};
    if (pids.size() != 1 || ::kill(pids[0], SIGKILL) != 0) {
      throw std::runtime_error("could not kill exactly one planner");
    }
    // tools/suite_summary.py excuses the exit of this process alone.
    std::cout << "E2E killed nav2_planner_host pid " << pids[0] << std::endl;
  }

  // With no planner and the fixed route out of reach, it must stop near here and stay there.
  void expect_stops()
  {
    const Point start = position_;
    const double begin = scorer_->tick_s();
    double driven = 0;
    const bool stopped = run_until(
      [&] {
        driven = std::max(driven, (position_ - start).norm());
        return holds() > holds_before_kill_ && speed_ < 0.1 &&
               (position_ - goal_xy_).norm() < kHoldRadius;
      }, kStopTime);
    const double took = scorer_->tick_s() - begin;
    const Point hold = goal_xy_;
    EXPECT_TRUE(stopped) << team << ": still moving " << kStopTime << " s after the planner died; "
                         << "goal (" << hold.x() << ", " << hold.y() << ")";
    EXPECT_LT((hold - start).norm(), kStopDistance);
    double farthest = 0;
    for (int i = 0; i < 200; ++i) {
      sample();
      farthest = std::max(farthest, (position_ - hold).norm());
      driven = std::max(driven, (position_ - start).norm());
      EXPECT_LT((goal_xy_ - hold).norm(), 1e-6) << "the hold moved";
    }
    EXPECT_LT(farthest, kHoldRadius) << "it left the hold";
    EXPECT_LT(driven, kStopDistance + kHoldRadius);
    double route = INFINITY;
    for (size_t i = 0; i + 1 < route_.points.size(); ++i) {
      route = std::min(
        route,
        sim::field::point_segment(position_, route_.points[i], route_.points[i + 1]));
    }
    EXPECT_GT(route, 1.0) << "too near the fixed route to show a hold";
    report_["planner_killed"] = {
      {"killed_xy", {start.x(), start.y()}}, {"hold_xy", {hold.x(), hold.y()}},
      {"stopped_after_s", took}, {"driven_m", driven}, {"farthest_from_hold_m", farthest},
      {"from_fixed_route_m", route}};
  }

  // Yaw rate and speed between two truth poses 0.1 s apart.
  static std::pair<double, double> motion(const Eigen::Matrix4d & a, const Eigen::Matrix4d & b)
  {
    return {std::abs(std::remainder(yaw_of(b) - yaw_of(a), 2 * M_PI)) / 0.1,
      (b.block<2, 1>(0, 3) - a.block<2, 1>(0, 3)).norm() / 0.1};
  }

  // In a game the chassis spins at its hold, at about 9 rad/s. Call before a push made in one;
  // push() checks the result itself.
  void stop_spinning()
  {
    drive("stop");
    double since = -1;
    const bool still = run_until(
      [&] {
        const auto now = scorer_->histories.at("sentry")->at(scorer_->tick_s() - 0.02);
        const auto before = scorer_->histories.at("sentry")->at(scorer_->tick_s() - 0.12);
        bool slow = false;
        if (now && before) {
          const auto [rate, speed] = motion(before->root, now->root);
          slow = rate < kStillRate && speed < kStillSpeed;
        }
        if (!slow) {since = -1;} else if (since < 0) {since = scorer_->tick_s();}
        return since >= 0 && scorer_->tick_s() - since >= kStillTime - 1e-6;
      }, kStillTimeout);
    if (!still) {
      throw std::runtime_error(phase_ + ": the chassis never came to rest before the push");
    }
  }

  // The board tracks its attitude from the gyro alone, which set_pose never moves: a turn, tilt
  // or drop made by a step stays in its heading. So every step keeps the settled orientation
  // and height. README "Field route".
  void push(const std::vector<Point> & via)
  {
    drive("stop");
    const auto settled = scorer_->histories.at("sentry")->at(scorer_->tick_s() - 0.02);
    const auto before = scorer_->histories.at("sentry")->at(scorer_->tick_s() - 0.12);
    if (!settled || !before) {throw std::runtime_error("no truth pose before the push");}
    const auto [rate, speed] = motion(before->root, settled->root);
    EXPECT_LT(rate, kStillRate) << phase_ << ": pushed while turning, rad/s";
    EXPECT_LT(speed, kStillSpeed) << phase_ << ": pushed while moving, m/s";
    EXPECT_LT(tilt_of(settled->root), kLevel) << phase_ << ": pushed while tilted";
    EXPECT_GE(field_.clearance(settled->root).distance, sim::field::kContactMargin)
      << phase_ << ": pushed while touching the field";
    pushes_.push_back({phase_, sim::PushCheck(scorer_->tick_s(), kSample)});
    pushing_ = true;
    const Eigen::Quaterniond q(Eigen::Matrix3d(settled->root.block<3, 3>(0, 0)));
    gz::msgs::Pose request;
    request.set_name("sentry");
    request.mutable_position()->set_z(settled->root(2, 3));
    request.mutable_orientation()->set_w(q.w());
    request.mutable_orientation()->set_x(q.x());
    request.mutable_orientation()->set_y(q.y());
    request.mutable_orientation()->set_z(q.z());
    for (const Point & goal : via) {
      while ((goal - position_).norm() > 1e-3) {
        const Point delta = goal - position_;
        const Point next = position_ + delta * std::min(1.0, 0.02 / delta.norm());
        request.mutable_position()->set_x(next.x());
        request.mutable_position()->set_y(next.y());
        if (!sim::gazebo::request("set_pose", request)) {
          throw std::runtime_error("set_pose failed");
        }
        carried_ = true;
        sample();
        position_ = next;
      }
    }
    carried_ = false;
    run_for(3.0);
  }

  // The state the next game starts from; the footprint must be clear with the kept heading.
  void expect_ready()
  {
    const auto now = scorer_->histories.at("sentry")->at(scorer_->tick_s() - 0.02);
    ASSERT_TRUE(now) << "no truth pose before the game";
    const Point xy = now->root.block<2, 1>(0, 3);
    const double tilt = tilt_of(now->root);
    const double clearance = field_.clearance(now->root).distance;
    const auto json = [](const std::optional<double> & v) {return v ? cb::Json(*v) : cb::Json();};
    report_["next_game_start"] = {
      {"xy", {xy.x(), xy.y()}}, {"z", now->root(2, 3)},
      {"yaw", yaw_of(now->root)}, {"tilt", tilt}, {"clearance", clearance},
      {"heading_error", json(heading_error_)}, {"map_error", json(map_error_)}};
    EXPECT_LT((xy - route_.points[0]).norm(), kHoldDrift)
      << "the robot must hold still before the game starts";
    EXPECT_LT(tilt, kLevel) << "the robot must stand level";
    EXPECT_GE(clearance, sim::field::kContactMargin) << "the robot must stand clear of the field";
    // Written so that NaN fails.
    EXPECT_TRUE(heading_error_ && std::abs(*heading_error_) <= kPushHeading)
      << "the MCB's heading is wrong or not measured now, rad: " << json(heading_error_);
    EXPECT_TRUE(map_error_ && *map_error_ <= kPushMapError)
      << "localization is wrong or not measured now, m: " << json(map_error_);
  }

  void finish_push()
  {
    if (pushing_) {pushes_.back().second.finish(scorer_->tick_s());}
    pushing_ = false;
  }

  // What holds for the carry alone too.
  void check_carry()
  {
    scorer_->check_lockstep();
    EXPECT_FALSE(pushes_.empty());
    for (const auto & [phase, push] : pushes_) {
      for (const auto & why : push.failures(kPushHeading, kPushMapError)) {
        ADD_FAILURE() << phase << " push: " << why;
      }
    }
    EXPECT_EQ(non_finite_, 0) << "heading or map errors were not finite";
    EXPECT_GT(samples_, 0);
    EXPECT_LE(missing_ * 100, samples_) << team << ": truth poses were missing";
    EXPECT_EQ(contacts_, 0) << team << ": the chassis footprint touched the field";
    EXPECT_EQ(zone_samples_, 0) << team << ": the chassis entered a zone it must stay out of";
  }

  void report()
  {
    finish_push();
    report_["carry_only"] = carry_only;
    if (!inject.empty()) {report_["injected"] = std::string(inject);}
    report_["non_finite_samples"] = non_finite_;
    report_["pushes"] = cb::Json::array();
    for (const auto & [phase, push] : pushes_) {
      report_["pushes"].push_back(
        {{"phase", phase}, {"samples", push.valid()}, {"expected_samples", push.expected()},
          {"longest_gap_s", push.longest_gap()}, {"max_heading_error_rad", push.max_heading()},
          {"max_map_error_m", push.max_map()}});
    }
    for (auto & [key, value] : legs_) {
      report_["doorway_leg"][key] = value;
    }
    const double sim_s = scorer_->tick_s() - started_.first;
    report_["real_time_factor"] = sim_s / std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_.second).count();
    report_["planner"] = nav2 ? "nav2" : "fixed";
    report_["trips"] = trips_;
    report_["zone_samples"] = zone_samples_;
    report_["plan_ms"] = plan_ms();
    report_["fixed_goal_samples"] = fixed_goals_;
    report_["team"] = std::string(team);
    report_["chassis_power_w"] = chassis_power;
    report_["backend"] = cb::options.backend;
    report_["min_clearance"] = min_clearance_;
    report_["max_navigation_error"] = max_error_;
    report_["max_map_error"] = max_map_error_;
    report_["contact_samples"] = contacts_;
    report_["samples"] = samples_;
    report_["missing_samples"] = missing_;
    report_["route_breaks"] = route_breaks_;
    report_["arrivals"] = arrivals_;
    report_["first_4m_s"] = four_m_ ? cb::Json(*four_m_) : cb::Json(nullptr);
    std::ofstream(cb::options.log_dir + "/route_report.jsonl") << report_.dump() << '\n';
    if (carry_only) {std::cout << "CARRY ONLY: this is not a two-game run" << std::endl;}
    std::cout << "ROUTE REPORT " << report_.dump() << std::endl;
  }

  void check()
  {
    check_carry();
    EXPECT_EQ(route_breaks_, 0) << team
                                << ": a goal was off the route or plan, or skipped a waypoint";
    if (nav2) {
      auto times = plan_ms();
      ASSERT_FALSE(times.empty()) << "Nav2 planned nothing";
      std::sort(times.begin(), times.end());
      EXPECT_LT(times[(times.size() * 95 + 99) / 100 - 1], 100.0) << "p95 planning time, wall ms";
      EXPECT_EQ(fixed_goals_, 0) << "it fell back to the fixed route";
      EXPECT_EQ(holds_before_kill_, 0) << "it held position with the planner running";
    }
    for (const auto & a : arrivals_) {
      const int i = a.at("waypoint");
      EXPECT_LE(a.at("truth_closest_m").get<double>(), route_.tolerance[i] + kEstimateAllowance)
        << team << " " << a.at("phase") << ": truth never came near waypoint " << i;
    }
  }

  const Route & route() const {return route_;}
  int goal() const {return goal_;}
  Point position() const {return position_;}
  double travelled() const {return travelled_;}
  void arm_clock()
  {
    armed_at_ = scorer_->tick_s();
    travelled_ = 0;
  }

private:
  static int holds()
  {
    std::ifstream log(cb::options.log_dir + "/stack.log");
    int out = 0;
    for (std::string line; std::getline(log, line); ) {
      out += line.find("HOLDING POSITION") != std::string::npos;
    }
    return out;
  }

  // Wall time from request to reply, from waypoint_nav's log of each accepted plan.
  static std::vector<double> plan_ms()
  {
    std::ifstream log(cb::options.log_dir + "/stack.log");
    std::vector<double> out;
    const std::string mark = "Planned in ";
    for (std::string line; std::getline(log, line); ) {
      const auto at = line.find(mark);
      if (at != std::string::npos) {out.push_back(std::stod(line.substr(at + mark.size())));}
    }
    return out;
  }

  // The fixed route's break and arrival checks, against the plans waypoint_nav logged.
  int nav2_breaks() const
  {
    const auto yaml = YAML::LoadFile(
      ament_index_cpp::get_package_share_directory("thornbots_nav") + "/config/nav2.yaml");
    const auto tolerance =
      yaml["waypoint_nav"]["ros__parameters"]["corner_tolerance_m"].as<double>();
    std::ifstream log(cb::options.log_dir + "/stack.log");
    return sim::plan_breaks(sim::read_plans(log), sent_goals_, tolerance + kEstimateAllowance);
  }

  // The newest transform, or none. `--inject` spoils it as a fault would.
  std::optional<geometry_msgs::msg::TransformStamped> newest(
    const std::string & target, const std::string & source)
  {
    geometry_msgs::msg::TransformStamped out;
    try {
      out = scorer_->tf.lookupTransform(target, source, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    if (inject.empty() || !pushing_) {return out;}
    const double t = scorer_->tick_s();
    if (carried_) {carry_end_ = t;}
    const bool stale = inject == "stale-carry" ? carried_ :
      inject == "stale-start" && !carried_ && t > carry_end_ + 2.5;
    // A dead publisher leaves its last transform in the buffer.
    if (stale) {return frozen_.emplace(target + source, out).first->second;}
    if (inject == "nan" && carried_ && !spoiled_ && source == "head_pitch") {
      spoiled_ = true;
      out.transform.rotation.z = NAN;
    }
    if (inject == "sparse" && std::lround(t / kSample) % 4 != 0) {return std::nullopt;}
    return out;
  }

  // The heading and map->root errors, each left empty without a fresh measurement.
  void measure(cb::Json & row)
  {
    const double now = scorer_->tick_s();
    const auto truth = [&](double stamp) {return scorer_->histories.at("sentry")->at(stamp);};
    const auto amcl = newest("map", "nav_odom");
    if (amcl) {
      const double stamp = ee::Scorer::stamp_s(amcl->header.stamp);
      if (stamp != amcl_stamp_) {amcl_seen_ = now;}
      amcl_stamp_ = stamp;
      row["amcl_age"] = now - amcl_seen_;
    }
    if (const auto map = newest("map", "root")) {
      const double stamp = ee::Scorer::stamp_s(map->header.stamp);
      row["map_age"] = now - stamp;
      const auto then = truth(stamp);
      if (then && amcl && sim::fresh(now - stamp, kMapAge) &&
        sim::fresh(now - amcl_seen_, kAmclAge))
      {
        const double error = std::hypot(
          map->transform.translation.x - then->root(0, 3),
          map->transform.translation.y - then->root(1, 3));
        row["map_error"] = error;
        map_error_ = error;
        if (error > max_map_error_.value("m", 0.0)) {
          max_map_error_ = {{"m", error}, {"truth_xy", {position_.x(), position_.y()}},
            {"phase", phase_}};
        }
      }
    }
    // root keeps field axes, so this is the MCB's head yaw in the field.
    if (const auto head = newest("odom", "head_pitch")) {
      const double stamp = ee::Scorer::stamp_s(head->header.stamp);
      row["heading_age"] = now - stamp;
      const auto then = truth(stamp);
      if (then && then->head && sim::fresh(now - stamp, kHeadingAge)) {
        const auto & q = head->transform.rotation;
        const double yaw = std::atan2(
          2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
        heading_error_ = std::remainder(yaw - yaw_of(*then->head), 2 * M_PI);
        row["heading_error"] = *heading_error_;
      }
    }
    non_finite_ += (heading_error_ && !std::isfinite(*heading_error_)) ||
      (map_error_ && !std::isfinite(*map_error_));
    if (pushing_) {pushes_.back().second.add(now, heading_error_, map_error_);}
  }

  void sample()
  {
    scorer_->run_to(scorer_->tick_s() + kSample);
    heading_error_.reset();
    map_error_.reset();
    if (!launch_->alive()) {throw std::runtime_error("stack exited; see stack.log");}
    for (int i = 0; i < 10; ++i) {control_->spin_once_some();}
    const double t = scorer_->tick_s() - 0.02;
    const auto pose = scorer_->histories.at("sentry")->at(t);
    const auto before = scorer_->histories.at("sentry")->at(t - 0.1);
    const auto middle = scorer_->histories.at("sentry")->at(t - kSample / 2);
    if (!pose || !before || !middle) {
      ++missing_;
      return;
    }
    const Point xy = pose->root.block<2, 1>(0, 3);
    const Point velocity = (xy - Point(before->root.block<2, 1>(0, 3))) / 0.1;
    speed_ = velocity.norm();
    if (armed_at_ && !carried_) {travelled_ += (xy - position_).norm();}
    position_ = xy;
    if (armed_at_ && !four_m_ && travelled_ >= 4.0) {four_m_ = scorer_->tick_s() - *armed_at_;}
    const auto clear = field_.clearance(pose->root);
    cb::Json row = {
      {"t", scorer_->tick_s()}, {"phase", phase_}, {"goal", goal_},
      {"xy", {xy.x(), xy.y()}}, {"yaw", yaw_of(pose->root)}, {"speed", speed_},
      {"clearance", clear.distance}, {"carried", carried_}};
    if (!estimates_.empty()) {
      const auto & [stamp, estimate] = estimates_.back();
      if (const auto then = scorer_->histories.at("sentry")->at(stamp)) {
        const double error = (estimate - Point(then->root.block<2, 1>(0, 3))).norm();
        row["estimate"] = {estimate.x(), estimate.y()};
        row["error"] = error;
        estimate_ = estimate;
        if (error > max_error_.value("m", 0.0)) {
          max_error_ = {{"m", error}, {"truth_xy", {xy.x(), xy.y()}}, {"phase", phase_}};
        }
      }
    }
    measure(row);
    trace_ << row.dump() << '\n';
    if (carried_) {return;}
    if (!min_clearance_.contains("m") || clear.distance < min_clearance_.at("m")) {
      min_clearance_ = {
        {"m", clear.distance}, {"truth_xy", {xy.x(), xy.y()}},
        {"wall_xy", {clear.wall.x(), clear.wall.y()}}, {"phase", phase_}};
    }
    ++samples_;
    if (std::min(clear.distance, field_.clearance(middle->root).distance) <
      sim::field::kContactMargin)
    {
      ++contacts_;
    }
    if (field_.in_zone(pose->root)) {++zone_samples_;}
    // Waypoints 1 and 2 belong to the fixed route alone.
    if (nav2 && armed_at_ && (goal_ == 1 || goal_ == 2)) {++fixed_goals_;}
    const double yaw_rate = std::abs(
      std::remainder(yaw_of(pose->root) - yaw_of(before->root), 2 * M_PI)) / 0.1;
    record_leg(xy, clear.distance, yaw_rate, row);
    if (!nav2) {record_arrival(xy);}
  }

  // Worst clearance and error on the doorway leg, between waypoints 1 and 2.
  void record_leg(const Point & xy, double clearance, double yaw_rate, const cb::Json & row)
  {
    const double a = route_.points[1].x(), b = route_.points[2].x();
    // Clear of both ends, where a waypoint handoff may slow down or turn.
    if ((!nav2 && goal_ != 1 && goal_ != 2) || xy.x() < std::min(a, b) + 0.1 ||
      xy.x() > std::max(a, b) - 0.1 ||
      // A Nav2 leg may cross these x values well away from the doorway.
      (nav2 && std::abs(xy.y() - route_.points[1].y()) > 0.5))
    {
      return;
    }
    auto & leg = legs_[turned_back() ? "returning" : "outbound"];
    if (leg.is_null()) {
      leg = {{"min_clearance_m", clearance}, {"max_cross_track_m", 0.0},
        {"max_error_m", 0.0}, {"min_clearance_x", xy.x()}, {"max_yaw_rate_rad_s", 0.0},
        {"spin_s", 0.0}, {"stall_s", 0.0}};
    }
    if (clearance < leg.at("min_clearance_m")) {
      leg["min_clearance_m"] = clearance;
      leg["min_clearance_x"] = xy.x();
    }
    leg["max_cross_track_m"] = std::max(
      leg.at("max_cross_track_m").get<double>(), std::abs(xy.y() - route_.points[1].y()));
    leg["max_error_m"] = std::max(leg.at("max_error_m").get<double>(), row.value("error", 0.0));
    leg["max_yaw_rate_rad_s"] =
      std::max(leg.at("max_yaw_rate_rad_s").get<double>(), yaw_rate);
    if (yaw_rate > 1.5) {leg["spin_s"] = leg.at("spin_s").get<double>() + kSample;}
    if (speed_ < 0.05) {leg["stall_s"] = leg.at("stall_s").get<double>() + kSample;}
  }

  void record_arrival(const Point & xy)
  {
    if (goal_ < 0) {return;}
    if (goal_ != last_goal_) {
      const bool adjacent = std::abs(goal_ - last_goal_) == 1;
      // Only a new game may jump, and only home; only the midway retreat may turn back early.
      if (last_goal_ >= 0 && !adjacent && !(phase_ == "between-games" && goal_ == 0)) {
        ++route_breaks_;
      }
      const bool abandoned = phase_ == "game2-retreat-midway" && last_goal_ == 2;
      if (last_goal_ >= 0 && adjacent && !abandoned) {
        arrivals_.push_back(
          {{"phase", phase_}, {"waypoint", last_goal_}, {"t", scorer_->tick_s()},
            {"truth_closest_m", closest_truth_}, {"estimate_closest_m", closest_estimate_}});
      }
      last_goal_ = goal_;
      closest_truth_ = closest_estimate_ = INFINITY;
    }
    closest_truth_ = std::min(closest_truth_, (xy - route_.points[goal_]).norm());
    closest_estimate_ = std::min(closest_estimate_, (estimate_ - route_.points[goal_]).norm());
  }

  std::string share_;
  Route route_;
  sim::field::ClearanceMap field_;
  std::ofstream trace_;
  std::shared_ptr<sim::SimTimeNode> control_;
  std::shared_ptr<ee::Scorer> scorer_;
  std::unique_ptr<sim::LaunchTree> launch_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goals_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  std::deque<std::pair<double, Point>> estimates_;
  Point position_ = Point::Zero(), estimate_ = Point::Zero();
  double speed_ = 0, travelled_ = 0, closest_truth_ = 0, closest_estimate_ = 0;
  bool carried_ = false, pushing_ = false, spoiled_ = false;
  std::vector<std::pair<std::string, sim::PushCheck>> pushes_;
  std::optional<double> heading_error_, map_error_;  // this sample's
  double amcl_stamp_ = 0, amcl_seen_ = 0, carry_end_ = 0;
  std::map<std::string, geometry_msgs::msg::TransformStamped> frozen_;
  int non_finite_ = 0;
  int goal_ = -1, last_goal_ = -1, contacts_ = 0, samples_ = 0, missing_ = 0, route_breaks_ = 0,
    zone_samples_ = 0, fixed_goals_ = 0, holds_before_kill_ = 0;
  Point goal_xy_ = Point::Zero();
  std::vector<sim::SentGoal> sent_goals_;
  std::pair<double, std::chrono::steady_clock::time_point> started_;
  cb::Json trips_ = cb::Json::array();
  std::string phase_ = "bringup";
  std::optional<double> armed_at_, four_m_;
  cb::Json report_, min_clearance_ = cb::Json::object(), max_error_ = cb::Json::object(),
    max_map_error_ = cb::Json::object(), arrivals_ = cb::Json::array();
  std::map<std::string, cb::Json> legs_;
};

// Runs only with --carry-only, under its own name: it never plays game two.
TEST(FieldRoute, CarryOnly)
{
  RouteRun run;
  run.start();
  run.phase("game1-advance");
  run.drive("simple");
  run.expect_settles(3);
  run.phase("between-games");
  run.referee("game_stage", 5);
  run.run_for(3.0);
  run.push_home({2, 1, 0});
  run.expect_ready();
  run.report();
  run.check_carry();
}

TEST(FieldRoute, TwoGamesWithRetreats)
{
  RouteRun run;
  run.start();

  run.phase("game1-advance");
  run.arm_clock();
  run.drive("simple");
  run.expect_settles(3);

  run.phase("game1-retreat");
  run.referee("current_hp", 200);
  run.expect_settles(0);

  run.phase("game1-hysteresis");
  run.referee("current_hp", 300);
  run.run_for(3.0);
  EXPECT_EQ(run.goal(), 0) << "HP between the thresholds must not leave home";

  run.phase("game1-readvance");
  run.referee("current_hp", 400);
  run.expect_settles(3);

  run.phase("between-games");
  run.referee("game_stage", 5);
  run.run_for(3.0);
  run.push_home({2, 1, 0});
  run.drive("simple");
  for (int stage : {1, 2, 3}) {
    run.referee("game_stage", stage);
    run.run_for(3.0);
  }
  EXPECT_EQ(run.goal(), 0) << "a new game must restart the route at home";
  run.expect_ready();

  run.phase("game2-advance");
  run.referee("game_stage", 4);
  const double x1 = run.route().points[1].x(), x2 = run.route().points[2].x();
  const bool inside = run.run_until(
    [&] {
      return (nav2 || run.goal() == 2) &&
             std::abs(run.position().x() - x1) > std::abs(x2 - x1) / 2;
    });
  EXPECT_TRUE(inside) << "game 2 never reached the doorway";

  run.phase("game2-retreat-midway");
  run.referee("current_hp", 200);
  EXPECT_TRUE(run.run_until([&] {return run.turned_back();}, 2.0))
    << "a retreat in the doorway must turn back";
  run.expect_settles(0);

  run.phase("game2-readvance");
  run.referee("current_hp", 400);
  run.expect_settles(3);

  if (nav2) {
    // Mid-field, on no leg of the fixed route: the fixed route would give no goal here.
    run.phase("off-route-advance");
    const double side = team == "blue" ? 1.0 : -1.0;
    run.stop_spinning();
    run.push({{side * 1.6, -1.6}, {side * 1.6, 0.8}});
    run.drive("simple");
    run.expect_settles(3);

    // The retreat needs a new plan. In the far half the way to the route's end stays metres
    // from the fixed route, so it cannot be joined either.
    run.phase("planner-killed");
    run.stop_spinning();
    run.push({{side * -1.6, -1.6}, {side * -1.6, 0.8}, {side * -3.0, 0.8}, {side * -3.0, 3.0}});
    run.drive("simple");
    const Point begin = run.position();
    EXPECT_TRUE(run.run_until([&] {return (run.position() - begin).norm() > 0.5;}, 10.0));
    run.kill_planner();
    run.referee("current_hp", 200);
    run.expect_stops();
  }

  run.report();
  run.check();
}
}  // namespace

int main(int argc, char ** argv)
{
  sim::die_with_parent();
  cb::options.stage = "mcb_route";
  cb::options.backend = "hosted";
  cb::parse_options(argc, argv);
  int keep = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--team" && i + 1 < argc) {
      team = argv[++i];
    } else if (arg == "--chassis-power" && i + 1 < argc) {
      chassis_power = std::stoi(argv[++i]);
    } else if (arg == "--carry-only") {
      carry_only = true;
    } else if (arg == "--inject" && i + 1 < argc) {
      inject = argv[++i];
      if (inject != "nan" && inject != "stale-carry" && inject != "stale-start" &&
        inject != "sparse")
      {
        throw std::invalid_argument("--inject takes nan, stale-carry, stale-start or sparse");
      }
    } else if (arg == "--planner" && i + 1 < argc) {
      nav2 = std::string(argv[++i]) == "nav2";
    } else {
      argv[keep++] = argv[i];
    }
  }
  argc = keep;
  testing::InitGoogleTest(&argc, argv);
  testing::GTEST_FLAG(filter) = std::string("FieldRoute.") +
    (carry_only ? "CarryOnly" : "TwoGamesWithRetreats");
  rclcpp::init(0, nullptr);
  const auto begin = std::chrono::steady_clock::now();
  const int result = RUN_ALL_TESTS();
  // tools/suite_summary.py requires this footer.
  const auto * unit = testing::UnitTest::GetInstance();
  std::cout << "=== " << unit->successful_test_count() << " passed";
  if (unit->failed_test_count()) {std::cout << ", " << unit->failed_test_count() << " failed";}
  std::cout << " in " << std::chrono::duration<double>(
    std::chrono::steady_clock::now() - begin).count() << "s ===" << std::endl;
  rclcpp::shutdown();
  return result;
}
