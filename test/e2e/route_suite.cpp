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

#include "sim/cv_suite_options.hpp"
#include "sim/e2e_harness.hpp"
#include "sim/field.hpp"
#include "sim/field_clearance.hpp"
#include "sim/gazebo_helpers.hpp"
#include "sim/planned_goals.hpp"
#include "sim/process.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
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

constexpr double kSample = 0.05;
constexpr double kLegTimeout = 120.0;
// how far truth may sit past a tolerance
constexpr double kEstimateAllowance = 0.35;
constexpr double kHoldDrift = 0.05;
// fallback_delay_s (1 s) plus two 0.1 s ticks at 1.7 m/s, then braking.
constexpr double kStopDistance = 2.2, kStopTime = 4.0, kHoldRadius = 0.3;

double yaw_of(const Eigen::Matrix4d & T) {return std::atan2(T(1, 0), T(0, 0));}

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
      // tools/suite_summary.py matches this line.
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

  bool turned_back() const
  {
    const double home = route_.points[0].x();
    return nav2 ?
           std::abs(goal_xy_.x() - home) < std::abs(position_.x() - home) - 0.1 :
           goal_ == 1;
  }

  void push_home(const std::vector<int> & via)
  {
    std::vector<Point> points;
    for (int index : via) {points.push_back(route_.points[index]);}
    push(points);
  }

  void kill_planner()
  {
    holds_before_kill_ = holds();
    route_breaks_ = nav2_breaks();
    // Only in this stack's process group.
    std::istringstream found(sim::capture(
        {"pgrep", "-g", std::to_string(launch_->pid()), "-f",
          "lib/thornbots_nav/nav2_planner_host"}));
    const std::vector<pid_t> pids{std::istream_iterator<pid_t>(found), {}};
    if (pids.size() != 1 || ::kill(pids[0], SIGKILL) != 0) {
      throw std::runtime_error("could not kill exactly one planner");
    }
    // tools/suite_summary.py matches this line.
    std::cout << "E2E killed nav2_planner_host pid " << pids[0] << std::endl;
  }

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

  void expect_holds_clear(const std::string & name, const std::vector<Point> & via)
  {
    phase(name);
    push(via);
    const Point start = position_;
    const int touched = contacts_;
    EXPECT_GT(last_clearance_, sim::field::kContactMargin) << name << " started in contact";
    const double begin = scorer_->tick_s();
    double nearest = INFINITY, fastest_spin = 0;
    drive("simple");
    const auto watch = [&] {
        nearest = std::min(nearest, last_clearance_);
        fastest_spin = std::max(fastest_spin, yaw_rate_);
      };
    const bool stopped = run_until(
      [&] {
        watch();
        return speed_ < 0.1 && (position_ - goal_xy_).norm() < kHoldRadius &&
               scorer_->tick_s() - begin > 1.0;
      }, kStopTime);
    const Point hold = goal_xy_;
    EXPECT_TRUE(stopped) << team << " " << name << ": still moving after " << kStopTime << " s";
    for (int i = 0; i < 200; ++i) {
      sample();
      watch();
      EXPECT_LT((goal_xy_ - hold).norm(), 1e-6) << "the hold moved";
      EXPECT_LT((position_ - hold).norm(), kHoldRadius) << "it left the hold";
    }
    EXPECT_EQ(contacts_, touched) << team << " " << name << ": it touched the field";
    EXPECT_GT(fastest_spin, 1.5) << "it never spun, so this shows nothing about spin room";
    report_["holds"][name] = {
      {"start_xy", {start.x(), start.y()}}, {"hold_xy", {hold.x(), hold.y()}},
      {"nearest_wall_m", nearest}, {"contact_samples", contacts_ - touched}};
  }

  void push(const std::vector<Point> & via)
  {
    drive("stop");
    for (const Point & goal : via) {
      while ((goal - position_).norm() > 1e-3) {
        const Point delta = goal - position_;
        const Point next = position_ + delta * std::min(1.0, 0.02 / delta.norm());
        if (!sim::gazebo::set_model_pose(
            "sentry", next.x(), next.y(), sim::gazebo::kZ, sim::gazebo::kSpawnYaw))
        {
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

  void report()
  {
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
    std::cout << "ROUTE REPORT " << report_.dump() << std::endl;
  }

  void check()
  {
    scorer_->check_lockstep();
    EXPECT_GT(samples_, 0);
    EXPECT_LE(missing_ * 100, samples_) << team << ": truth poses were missing";
    EXPECT_EQ(contacts_, 0) << team << ": the chassis footprint touched the field";
    EXPECT_EQ(route_breaks_, 0) << team
                                << ": a goal was off the route or plan, or skipped a waypoint";
    EXPECT_EQ(zone_samples_, 0) << team << ": the chassis entered a zone it must stay out of";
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

  int nav2_breaks() const
  {
    const auto yaml = YAML::LoadFile(
      ament_index_cpp::get_package_share_directory("thornbots_nav") + "/config/nav2.yaml");
    const auto tolerance =
      yaml["waypoint_nav"]["ros__parameters"]["corner_tolerance_m"].as<double>();
    std::ifstream log(cb::options.log_dir + "/stack.log");
    return sim::plan_breaks(sim::read_plans(log), sent_goals_, tolerance + kEstimateAllowance);
  }

  void sample()
  {
    scorer_->run_to(scorer_->tick_s() + kSample);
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
    yaw_rate_ = std::abs(std::remainder(yaw_of(pose->root) - yaw_of(before->root), 2 * M_PI)) / 0.1;
    if (armed_at_ && !carried_) {travelled_ += (xy - position_).norm();}
    position_ = xy;
    if (armed_at_ && !four_m_ && travelled_ >= 4.0) {four_m_ = scorer_->tick_s() - *armed_at_;}
    const auto clear = field_.clearance(pose->root);
    last_clearance_ = clear.distance;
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
    try {
      const auto map = scorer_->tf.lookupTransform("map", "root", tf2::TimePointZero);
      const double stamp = ee::Scorer::stamp_s(map.header.stamp);
      if (const auto then = scorer_->histories.at("sentry")->at(stamp)) {
        const double error = std::hypot(
          map.transform.translation.x - then->root(0, 3),
          map.transform.translation.y - then->root(1, 3));
        row["map_error"] = error;
        if (error > max_map_error_.value("m", 0.0)) {
          max_map_error_ = {{"m", error}, {"truth_xy", {xy.x(), xy.y()}}, {"phase", phase_}};
        }
      }
    } catch (const tf2::TransformException &) {
    }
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
    if (nav2 && armed_at_ && (goal_ == 1 || goal_ == 2)) {++fixed_goals_;}
    record_leg(xy, clear.distance, yaw_rate_, row);
    if (!nav2) {record_arrival(xy);}
  }

  void record_leg(const Point & xy, double clearance, double yaw_rate, const cb::Json & row)
  {
    const double a = route_.points[1].x(), b = route_.points[2].x();
    if ((!nav2 && goal_ != 1 && goal_ != 2) || xy.x() < std::min(a, b) + 0.1 ||
      xy.x() > std::max(a, b) - 0.1 ||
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
  double speed_ = 0, yaw_rate_ = 0, last_clearance_ = INFINITY;
  double travelled_ = 0, closest_truth_ = 0, closest_estimate_ = 0;
  bool carried_ = false;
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
  EXPECT_LT((run.position() - run.route().points[0]).norm(), kHoldDrift)
    << "the robot must hold still before the game starts";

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
    run.phase("off-route-advance");
    const double side = team == "blue" ? 1.0 : -1.0;
    run.push({{side * 1.6, -1.6}, {side * 1.6, 0.8}});
    run.drive("simple");
    run.expect_settles(3);

    // Must be far enough from the fixed route that it cannot be joined.
    run.phase("planner-killed");
    run.push({{side * -1.6, -1.6}, {side * -1.6, 0.8}, {side * -3.0, 0.8}, {side * -3.0, 3.0}});
    run.drive("simple");
    const Point begin = run.position();
    EXPECT_TRUE(run.run_until([&] {return (run.position() - begin).norm() > 0.5;}, 10.0));
    run.kill_planner();
    run.referee("current_hp", 200);
    run.expect_stops();

    // 0.36 m from the wall: clear, but too near to spin. The opponent's side, because near our
    // own doorway the fixed route takes over from the hold.
    run.expect_holds_clear(
      "hold-beside-wall", {{side * -3.0, 3.0}, {side * -3.0, 3.63}, {side * -3.9, 3.63}});
    run.expect_holds_clear(
      "hold-in-doorway", {{side * -3.0, 3.0}, {side * -3.0, 0.8}, {side * -3.6, 0.1},
        {side * -3.66, -0.45}, {side * -4.8, -0.45}});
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
    } else if (arg == "--planner" && i + 1 < argc) {
      nav2 = std::string(argv[++i]) == "nav2";
    } else {
      argv[keep++] = argv[i];
    }
  }
  argc = keep;
  testing::InitGoogleTest(&argc, argv);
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
