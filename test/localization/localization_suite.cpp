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

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "dji_serial_bridge/msg/ref_sys_status.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sim/combat.hpp"
#include "sim/drift_score.hpp"
#include "sim/gazebo_helpers.hpp"
#include "sim/field.hpp"
#include "sim/field_clearance.hpp"
#include "sim/match_scenario.hpp"
#include "sim/process.hpp"
#include "sim/suite_timing.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <gtest/gtest.h>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>
namespace {
using Point = std::array<double, 2>;
using Pose = std::array<double, 3>;
using Leg = std::array<double, 3>;
using Clock = std::chrono::steady_clock;
namespace timing = sim::suite_timing;
constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxDelta = sim::drift::kMaxTruthError;
constexpr char kLogDir[] = "/tmp/localization_drift_tests";
struct Options {
  std::string suite = "drift", backend = "amcl", scenario, rtf = "0";
  bool gui = true, rf2o = true, restart = false;
  double speed = 4.0, accel = 20.0, spawn_yaw = sim::gazebo::kSpawnYaw;
  double spawn_x = sim::field::kLoopCentre[0], spawn_y = sim::field::kLoopCentre[1];
  double slip = 0.05, drift = 0.002, seconds = 45.0;
} options;
std::vector<std::string> scenario_names = {
    "baseline",         "noise_correction",
    "drift_correction", "drift_correction_obstacle",
    "moving_obstacles", "real_accel",
    "jerk_with_motion", "odom_stuck",
    "scan_degraded",    "parked_push"};
// Side of the square loop around sim::field::kLoopCentre; 2 m fits between the
// Central Wall and blue's Side High Ground (README "Geometry and helpers").
constexpr double kLoopSide = 2.0;
std::array<Leg, 4> loop_legs() {
  const double s = options.speed, d = kLoopSide / s;
  return {{{0.0, -s, d}, {s, 0.0, d}, {0.0, s, d}, {-s, 0.0, d}}};
}
// The corner leg i ends at, in the frame of Helper::truth (spawn-relative when mapping).
Point loop_corner(size_t i) {
  constexpr double kSide[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
  const bool booted = options.backend == "mapping";
  return {sim::field::kLoopCentre[0] - (booted ? options.spawn_x : 0.0) +
              kSide[i % 4][0] * kLoopSide / 2,
          sim::field::kLoopCentre[1] - (booted ? options.spawn_y : 0.0) +
              kSide[i % 4][1] * kLoopSide / 2};
}
std::string fixed(double value, int precision = 4) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(precision) << value;
  return out.str();
}
std::string elapsed(double value) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(1) << std::setw(5) << value;
  return out.str();
}
std::string pose_string(const Pose &p) {
  return "(" + fixed(p[0], 6) + ", " + fixed(p[1], 6) + ", " + fixed(p[2], 6) +
         ")";
}
double distance(const Point &a, const Point &b) {
  return std::hypot(a[0] - b[0], a[1] - b[1]);
}
Point xy(const Pose &p) { return {p[0], p[1]}; }
std::vector<std::string> log_errors(const std::string &text) {
  std::vector<std::string> errors;
  std::istringstream input(text);
  std::string line;
  while (std::getline(input, line)) {
    auto low = line;
    std::transform(low.begin(), low.end(), low.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    if (low.find("failed to meet update rate") != std::string::npos) {
      continue;
    }
    if (low.find("[error]") != std::string::npos ||
        low.find("traceback") != std::string::npos ||
        low.find("segmentation fault") != std::string::npos) {
      errors.push_back(line);
    }
  }
  return errors;
}
struct Scenario {
  std::string name;
  bool passed = false, skipped = false;
  std::vector<std::string> details;
  explicit Scenario(std::string value) : name(std::move(value)) {}
  void log(const std::string &text) {
    std::cout << "    " << text << std::endl;
    details.push_back(text);
  }
  void result(bool ok, const std::string &text) {
    passed = ok;
    const std::string status = ok ? "PASS" : "FAIL";
    std::cout << "  [" << status << "] " << name << ": " << text << std::endl;
    details.push_back(status + ": " + text);
  }
};
class Helper : public rclcpp::Node {
public:
  Helper(const std::string &parent_frame, const std::string &child_frame)
      : Node("localization_drift_test_helper",
             rclcpp::NodeOptions().parameter_overrides(
                 {rclcpp::Parameter("use_sim_time", true)})),
        parent(parent_frame), child(child_frame), buffer(get_clock()),
        listener(buffer) {
    referee = create_publisher<dji_serial_bridge::msg::RefSysStatus>(
        "/dji_serial_bridge/ref_sys", 10);
    // Team assignment is independent of truth and the simulated clock.
    referee_timer = create_wall_timer(std::chrono::milliseconds(100),
                                     [this] { publish_referee(); });
    command = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    scan_sub = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
          ++scan_count;
          check_scan(*scan);
        });
    raw_scan_sub = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan_raw", 10,
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
          ++raw_scan_count;
          check_scan(*scan);
        });
    truth_sub = create_subscription<nav_msgs::msg::Odometry>(
        "/sim/raw_odom", 10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          // A blank map starts at the spawn. `none` reports field coordinates: its
          // navigation pose adds the referee start, which the launch puts at the spawn.
          const bool booted = options.backend == "mapping";
          truth = Point{msg->pose.pose.position.x - (booted ? options.spawn_x : 0.0),
                        msg->pose.pose.position.y - (booted ? options.spawn_y : 0.0)};
          const auto &q = msg->pose.pose.orientation;
          truth_yaw = std::atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z));
          yaw_range[0] = std::min(yaw_range[0], truth_yaw);
          yaw_range[1] = std::max(yaw_range[1], truth_yaw);
          track_posture(msg->pose.pose, rclcpp::Time(msg->header.stamp).seconds());
        });
    joint_sub = create_subscription<sensor_msgs::msg::JointState>(
        "/sim/raw_joint_states", 10,
        [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
          const auto found =
              std::find(msg->name.begin(), msg->name.end(), "headlink");
          if (found != msg->name.end()) {
            head_yaw = msg->position.at(
                static_cast<size_t>(found - msg->name.begin()));
            head_range[0] = std::min(head_range[0], *head_yaw);
            head_range[1] = std::max(head_range[1], *head_yaw);
          }
        });
    // The map backend's own output: /scan comes from upstream of it.
    if (options.backend == "amcl" || options.backend == "mapping") {
      backend_sub = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          options.backend == "amcl" ? "/amcl_pose" : "/pose", 10,
          [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
            backend_stamp = rclcpp::Time(msg->header.stamp).seconds();
          });
    }
    reset_yaw_range();
  }
  std::string parent, child;
  std::optional<double> backend_stamp;
  // Why the localization under test stopped working since `started`; empty if it has not.
  std::string stalled(double started, int scans_before) {
    if (backend_sub) return sim::drift::backend_stall(backend_stamp, started, now_s());
    return scan_count > scans_before ? "" : "scan count did not advance";
  }
  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command;
  rclcpp::Publisher<dji_serial_bridge::msg::RefSysStatus>::SharedPtr referee;
  double last_referee = -1.0;
  size_t referee_count = 0;
  void publish_referee() {
    dji_serial_bridge::msg::RefSysStatus msg;
    msg.header.stamp = now();
    msg.robot_id = 7;
    msg.is_on_blue_team = true;
    referee->publish(msg);
    ++referee_count;
    last_referee = now_s();
  }
  int scan_count = 0, raw_scan_count = 0, invalid_scans = 0;
  std::optional<Point> truth;
  std::optional<std::vector<rclcpp::Parameter>> ingress_params;
  double truth_yaw = 0.0;
  std::optional<double> head_yaw;
  Pose yaw_range{}, head_range{};
  double now_s() { return get_clock()->now().seconds(); }
  void spin_wall(double seconds) {
    if (!rclcpp::ok()) {
      throw std::runtime_error("suite interrupted");
    }
    const auto end = Clock::now() + std::chrono::duration<double>(seconds);
    while (rclcpp::ok() && Clock::now() < end) {
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  void spin_for(double seconds) {
    if (!rclcpp::ok()) {
      throw std::runtime_error("suite interrupted");
    }
    const auto end = Clock::now() + std::chrono::duration<double>(
                                        std::max(3.0 * seconds, seconds + 5.0));
    std::optional<double> start;
    while (rclcpp::ok() && Clock::now() < end) {
      rclcpp::spin_some(shared_from_this());
      const double t = now_s();
      if (!start && t > 0.0) {
        start = t;
      }
      if (start && t - *start >= seconds) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (!rclcpp::ok()) {
      throw std::runtime_error("suite interrupted");
    }
    RCLCPP_WARN(get_logger(),
                "spin_for: wall-clock cap hit before %gs of sim time", seconds);
  }
  bool wait_truth(double timeout = 10.0) {
    const auto end = Clock::now() + std::chrono::duration<double>(timeout);
    while (Clock::now() < end) {
      if (truth) {
        return true;
      }
      spin_wall(0.1);
    }
    return false;
  }
  bool scans_flowing(int count = 10, double timeout = 60.0) {
    scan_count = raw_scan_count = invalid_scans = 0;
    const auto end = Clock::now() + std::chrono::duration<double>(timeout);
    while (Clock::now() < end) {
      if (scan_count >= count && raw_scan_count >= count) {
        return invalid_scans == 0;
      }
      spin_wall(0.1);
    }
    return false;
  }
  std::optional<Pose> transform(const std::string &from, const std::string &to,
                                double timeout = 2.0) {
    const auto end = Clock::now() + std::chrono::duration<double>(timeout);
    do {
      try {
        const auto tf = buffer.lookupTransform(from, to, tf2::TimePointZero);
        const auto &t = tf.transform.translation;
        const auto &q = tf.transform.rotation;
        return Pose{t.x, t.y,
                    std::atan2(2 * (q.w * q.z + q.x * q.y),
                               1 - 2 * (q.y * q.y + q.z * q.z))};
      } catch (const tf2::TransformException &) {
        if (Clock::now() >= end) return std::nullopt;
        // TF's listener has its own thread; the fixture must also keep spinning.
        spin_wall(0.01);
      }
    } while (rclcpp::ok());
    return std::nullopt;
  }
  std::optional<Pose> correction(double timeout = 2.0) {
    return transform(parent, child, timeout);
  }
  std::optional<Point> root(double timeout = 2.0) {
    const auto p = transform(parent, "root", timeout);
    return p ? std::optional<Point>(xy(*p)) : std::nullopt;
  }
  std::optional<Pose> wait_correction(double timeout = 30.0) {
    const auto end = Clock::now() + std::chrono::duration<double>(timeout);
    while (Clock::now() < end) {
      const auto p = correction(0.0);
      if (p) {
        return p;
      }
      spin_wall(0.1);
    }
    return std::nullopt;
  }
  template <typename Service>
  typename Service::Response::SharedPtr
  call(const std::string &name, typename Service::Request::SharedPtr request,
       double timeout = 10.0) {
    const auto client = create_client<Service>(name);
    if (!client->wait_for_service(std::chrono::duration<double>(timeout))) {
      throw std::runtime_error(name + " not available");
    }
    auto future = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(
            shared_from_this(), future,
            std::chrono::duration<double>(timeout)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      throw std::runtime_error(name + " call timed out");
    }
    return future.get();
  }
  std::string trigger(const std::string &name) {
    return call<std_srvs::srv::Trigger>(
               name, std::make_shared<std_srvs::srv::Trigger::Request>())
        ->message;
  }
  void set_params(const std::string &name,
                  const std::vector<rclcpp::Parameter> &parameters) {
    auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    for (const auto &param : parameters) {
      req->parameters.push_back(param.to_parameter_msg());
    }
    const auto reply = call<rcl_interfaces::srv::SetParameters>(name, req);
    for (const auto &result : reply->results) {
      if (!result.successful) {
        throw std::runtime_error(name + " rejected params: " + result.reason);
      }
    }
  }
  void reset_yaw_range() {
    yaw_range = {INFINITY, -INFINITY, 0};
    head_range = {INFINITY, -INFINITY, 0};
    reset_posture();
  }
  void reset_posture() { posture = {}; }
  // Diagnostic only: a robot pressed against a wall tilts, and its lidar with it.
  std::string posture_summary() const {
    std::string text = "max tilt " + fixed(posture.tilt * 180 / kPi, 1) + " deg";
    if (!std::isfinite(posture.gap)) return text + ", no wall within reach";
    return text + ", min wall gap " + fixed(posture.gap, 3) + " m at (" +
           fixed(posture.at[0], 2) + ", " + fixed(posture.at[1], 2) + ")" +
           (posture.gap < sim::field::kContactMargin ? ", WALL CONTACT" : "");
  }
  std::string yaw_ranges() {
    const auto fmt = [](const Pose &range) {
      return range[0] > range[1] ? "none"
                                 : fixed(range[0] * 180 / kPi, 2) + ".." +
                                       fixed(range[1] * 180 / kPi, 2) + " deg";
    };
    return "true yaw " + fmt(yaw_range) + ", head yaw " + fmt(head_range) + ", " +
           posture_summary();
  }
  void drive(double vx, double vy, double duration, double accel = -1.0) {
    if (accel < 0.0) {
      accel = options.accel;
    }
    const double speed = std::hypot(vx, vy);
    if (speed <= 1e-6 || !wait_truth()) {
      geometry_msgs::msg::Twist msg;
      msg.linear.x = vx;
      msg.linear.y = vy;
      const double end = now_s() + duration;
      while (now_s() < end) {
        command->publish(msg);
        spin_for(0.1);
      }
      command->publish(geometry_msgs::msg::Twist{});
      spin_for(0.2);
      return;
    }
    drive_to({(*truth)[0] + vx * duration, (*truth)[1] + vy * duration}, speed, accel);
  }
  // `target` is in the frame of `truth`, which must have arrived.
  void drive_to(const Point &target, double speed, double accel) {
    constexpr double period = 0.1;
    const double duration = distance(target, *truth) / speed;
    double safety = now_s() + std::max(duration * 3.0, duration + 5.0);
    if (accel != 0.0) {
      safety += 2 * std::sqrt(speed * duration / accel);
    }
    double speed_cmd = 0.0;
    while (now_s() < safety) {
      const double dx = target[0] - (*truth)[0], dy = target[1] - (*truth)[1],
                   dist = std::hypot(dx, dy);
      if (dist <= 0.03) {
        break;
      }
      double speed_now = std::min(speed, dist / period);
      if (accel != 0.0) {
        const double at = accel * period;
        speed_now = std::min({speed_now, speed_cmd + at,
                              std::sqrt(at * at + 2 * accel * dist) - at});
      }
      speed_cmd = speed_now;
      const double c = std::cos(truth_yaw), s = std::sin(truth_yaw);
      geometry_msgs::msg::Twist msg;
      msg.linear.x = speed_now * (c * dx + s * dy) / dist;
      msg.linear.y = speed_now * (-s * dx + c * dy) / dist;
      command->publish(msg);
      spin_for(period);
    }
    if (now_s() >= safety) {
      RCLCPP_WARN(get_logger(),
                  "drive: hit safety cap %.3fm short of intended "
                  "endpoint (%.3f, %.3f)",
                  distance(target, *truth), target[0], target[1]);
    }
    command->publish(geometry_msgs::msg::Twist{});
    spin_for(0.2);
  }

private:
  struct Posture {
    double tilt = 0.0, gap = INFINITY;  // rad, m
    Point at{};                         // field position of the smallest gap
  } posture;
  sim::field::ClearanceMap walls{ament_index_cpp::get_package_share_directory("sim")};
  double gap_stamp = -1.0;
  void track_posture(const geometry_msgs::msg::Pose &pose, double stamp) {
    const auto &q = pose.orientation;
    posture.tilt = std::max(posture.tilt, std::acos(std::clamp(
        1.0 - 2.0 * (q.x * q.x + q.y * q.y), -1.0, 1.0)));
    if (std::abs(stamp - gap_stamp) < 0.05) return;  // the gap costs more than the tilt
    gap_stamp = stamp;
    const auto &p = pose.position;
    const double gap = walls.clearance(sim::combat::pose_matrix(
        {p.x, p.y, p.z}, Eigen::Quaterniond(q.w, q.x, q.y, q.z))).distance;
    if (gap < posture.gap) {
      posture.gap = gap;
      posture.at = {p.x, p.y};
    }
  }
  void check_scan(const sensor_msgs::msg::LaserScan &scan) {
    const bool valid = scan.ranges.size() == 720 &&
        scan.intensities.size() == scan.ranges.size() &&
        scan.header.frame_id == "lidar" &&
        std::abs(scan.angle_min + M_PI) < 1e-6 &&
        std::abs(scan.angle_max - M_PI) < 1e-6 &&
        std::abs(scan.angle_increment - 2 * M_PI / 719) < 1e-7 &&
        std::abs(scan.range_min - 0.05) < 1e-6 &&
        std::abs(scan.range_max - 12.0) < 1e-6 &&
        scan.scan_time > 0.08 && scan.scan_time < 0.10 &&
        std::abs(scan.time_increment * 719 - scan.scan_time) < 1e-6 &&
        std::all_of(scan.ranges.begin(), scan.ranges.end(), [&scan](float r) {
          return r == INFINITY ||
                 (std::isfinite(r) && r >= scan.range_min && r <= scan.range_max);
        });
    if (!valid && invalid_scans++ == 0)
      RCLCPP_ERROR(get_logger(), "sim lidar scan format violates the A2M8 contract");
  }
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub, raw_scan_sub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_sub;
  rclcpp::TimerBase::SharedPtr referee_timer;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr backend_sub;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub;
};
std::unique_ptr<sim::LaunchTree> sim_tree, actor_tree;
std::shared_ptr<Helper> shared_helper;
std::vector<rclcpp::Parameter> defaults;
std::vector<std::string> spawned;
int robot_runs = 0, actor_runs = 0;
std::vector<std::string>
launch_command(const std::map<std::string, std::string> &args) {
  std::vector<std::string> command{"ros2", "launch", "sim",
                                   "localization_tests.launch.py"};
  for (const auto &entry : args) {
    command.push_back(entry.first + ":=" + entry.second);
  }
  return command;
}
void stop_actor() { actor_tree.reset(); }
void stop_sim() {
  timing::Phase phase("teardown");
  stop_actor();
  timing::set_sim_clock({});
  shared_helper.reset();
  sim_tree.reset();
  spawned.clear();
}
class Stack {
public:
  std::unique_ptr<sim::LaunchTree> robot;
  std::shared_ptr<Helper> helper;
  size_t sim_log_start = 0;
  ~Stack() {
    timing::Phase phase("teardown");
    stop_actor();
    if (helper != shared_helper) {
      timing::set_sim_clock({});
      helper.reset();
    }
    robot.reset();
  }
  std::string log_text() {
    std::string text = robot ? robot->read_log() : "";
    if (sim_tree) {
      std::istringstream input(sim_tree->read_log().substr(sim_log_start));
      std::string line;
      while (std::getline(input, line)) {
        if (line.rfind("[rviz2", 0) != 0) {
          text += line + '\n';
        }
      }
    }
    return text;
  }
};
std::unique_ptr<Stack> run_stack(bool noise,
                                 std::vector<rclcpp::Parameter> params = {},
                                 std::string backend = "") {
  if (backend.empty()) {
    backend = options.backend;
  }
  const std::string parent = backend == "none" ? "nav_odom" : "map",
                    child = backend == "none" ? "root" : "nav_odom";
  std::filesystem::create_directories(kLogDir);
  auto stack = std::make_unique<Stack>();
  const auto helper_for = [&] {
    if (shared_helper &&
        (shared_helper->parent != parent || shared_helper->child != child)) {
      timing::set_sim_clock({});
      shared_helper.reset();
    }
    if (!shared_helper) {
      shared_helper = std::make_shared<Helper>(parent, child);
    } else {
      shared_helper->spin_wall(0.1);
      shared_helper->buffer.clear();
    }
    return shared_helper;
  };
  std::map<std::string, std::string> args{
      {"run_tests", "false"},
      {"headless", options.gui ? "false" : "true"},
      {"real_time_factor", options.rtf},
      {"backend", backend},
      {"use_rf2o", options.rf2o ? "true" : "false"}};
  params.emplace_back("odom_noise_enabled", noise);
  if (std::none_of(params.begin(), params.end(), [](const auto &p) {
        return p.get_name() == "odom_slip_ratio";
      })) {
    params.emplace_back("odom_slip_ratio", 0.02);
  }
  const auto prepare_ingress = [&](Helper &helper) {
    helper.ingress_params.reset();
    if (backend != "amcl") return;
    helper.ingress_params = params;
    // Fault injection begins at the scenario origin, after production startup.
    for (auto &p : params) {
      if (p.get_name() == "odom_noise_enabled") {
        p = rclcpp::Parameter("odom_noise_enabled", false);
      } else if (p.get_name() == "odom_slip_ratio") {
        p = rclcpp::Parameter("odom_slip_ratio", 0.0);
      }
    }
  };
  if (options.restart) {
    stack->helper = std::make_shared<Helper>(parent, child);
    prepare_ingress(*stack->helper);
    timing::set_sim_clock([helper = stack->helper] { return helper->now_s(); });
    for (const auto &p : params) {
      args[p.get_name()] = p.value_to_string();
    }
    stack->robot = std::make_unique<sim::LaunchTree>(
        "stack", launch_command(args),
        // One log each: run_suite.sh checks them all after the run.
        std::string(kLogDir) + "/stack_" + std::to_string(++robot_runs) + ".log");
    return stack;
  }
  if (sim_tree &&
      (!sim_tree->alive() ||
       sim_tree->read_log().find("process has died") != std::string::npos)) {
    std::cout
        << "[sim] the shared sim exited or lost a process; starting a new one"
        << std::endl;
    stop_sim();
  }
  {
    timing::Phase phase("reset");
    stack->helper = helper_for();
  }
  timing::set_sim_clock([helper = stack->helper] { return helper->now_s(); });
  auto &helper = *stack->helper;
  prepare_ingress(helper);
  if (!sim_tree) {
    timing::Phase phase("sim_start");
    sim_tree = std::make_unique<sim::LaunchTree>(
        "sim",
        launch_command({{"run_tests", "false"},
                        {"part", "sim"},
                        {"backend", backend},
                        {"headless", options.gui ? "false" : "true"},
                        {"real_time_factor", options.rtf}}),
        std::string(kLogDir) + "/sim.log");
    const auto end = Clock::now() + std::chrono::seconds(90);
    while (!helper.wait_truth(1.0)) {
      if (sim_tree->read_log().find("process has died") != std::string::npos ||
          Clock::now() > end) {
        sim_tree.reset();
        throw std::runtime_error(
            "sim never published /sim/raw_odom; see sim.log");
      }
    }
    auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    req->names = {"odom_noise_enabled",     "odom_drift_stddev",
                  "odom_jitter_stddev",     "odom_jerk_stddev",
                  "odom_jerk_bias_enabled", "odom_jerk_bias_x",
                  "odom_jerk_bias_y",       "odom_slip_ratio"};
    const auto reply = helper.call<rcl_interfaces::srv::GetParameters>(
        "/pose_emulator/get_parameters", req, 30.0);
    defaults.clear();
    for (size_t i = 0; i < req->names.size(); ++i) {
      rcl_interfaces::msg::Parameter msg;
      msg.name = req->names[i];
      msg.value = reply->values.at(i);
      defaults.push_back(rclcpp::Parameter::from_parameter_msg(msg));
    }
  }
  {
    timing::Phase phase("reset");
    helper.command->publish(geometry_msgs::msg::Twist{});
    helper.spin_for(0.2);
    stop_actor();
    for (const auto &name : spawned) {
      if (!sim::gazebo::remove_model(name)) {
        throw std::runtime_error("could not remove '" + name +
                                 "' from the world");
      }
    }
    // Raw odometry boots at this spawn; the EKF seed requires it near zero.
    if (!sim::gazebo::teleport(options.spawn_x, options.spawn_y, sim::gazebo::kZ,
                               options.spawn_yaw)) {
      throw std::runtime_error("teleport back to spawn failed");
    }
    helper.spin_for(0.5);
    const auto names = sim::gazebo::model_names();
    if (!names) {
      throw std::runtime_error("gz scene/info did not answer");
    }
    for (const auto &name : spawned) {
      if (std::find(names->begin(), names->end(), name) != names->end()) {
        throw std::runtime_error("still in the world after removal: " + name);
      }
    }
    spawned.clear();
    auto values = defaults;
    for (const auto &p : params) {
      const auto found =
          std::find_if(values.begin(), values.end(), [&](const auto &value) {
            return value.get_name() == p.get_name();
          });
      if (found == values.end()) {
        values.push_back(p);
      } else {
        *found = p;
      }
    }
    helper.set_params("/pose_emulator/set_parameters", values);
    helper.trigger("/pose_emulator/reset");
  }
  {
    timing::Phase phase("bringup");
    args["part"] = "robot";
    ++robot_runs;
    const auto log = std::string(kLogDir) + "/robot_" +
                     std::to_string(robot_runs) + ".log";
    stack->robot = std::make_unique<sim::LaunchTree>(
        "robot", launch_command(args), log);
    const auto referee_start = helper.referee_count;
    const auto end = Clock::now() + std::chrono::seconds(30);
    while (Clock::now() < end) {
      if (helper.root(0.0)) {
        stack->sim_log_start = sim_tree->read_log().size();
        return stack;
      }
      helper.spin_wall(0.1);
    }
    const auto available = [&](const std::string &from, const std::string &to) {
      return helper.transform(from, to, 0.0) ? "ready" : "missing";
    };
    throw std::runtime_error(
        "localization startup failed after 30s: referee published=" +
        std::to_string(helper.referee_count - referee_start) + " readers=" +
        std::to_string(helper.referee->get_subscription_count()) +
        " sim=" + fixed(helper.now_s()) + " last_referee=" + fixed(helper.last_referee) +
        " odom->root=" +
        std::string(available("odom", "root")) + ", nav_odom->odom=" +
        available("nav_odom", "odom") + ", map->nav_odom=" +
        (backend == "none" ? "not requested" : available("map", "nav_odom")) +
        "; see " + log);
  }
}
bool ready(Scenario &sc, Helper &helper) {
  timing::Phase phase("bringup");
  const bool ok = helper.scans_flowing();
  sc.log(ok ? "stack ready: >= 10 valid A2M8 /scan and /scan_raw messages"
            : "stack NOT ready: A2M8 format invalid or fewer than 10 scans "
              "on both topics within 60.0s");
  if (!ok) {
    sc.result(
        false,
        "stack failed to reach a healthy /scan rate in time -- see log above");
    return false;
  }
  if (helper.ingress_params) {
    if (!helper.wait_correction(45.0) || !helper.root(30.0) ||
        !helper.wait_truth()) {
      sc.result(false, "AMCL ingress requires the seeded navigation TF and truth");
      return false;
    }
    auto route = sim::match_scenario::routes().at("sentry");
    route.push_back(sim::field::kLoopCentre);
    for (const auto &target : route) {
      const double dx = target[0] - (*helper.truth)[0],
                   dy = target[1] - (*helper.truth)[1],
                   dist = std::hypot(dx, dy);
      if (dist > 0.03) {
        constexpr double speed = sim::match_scenario::kRouteSpeed;
        helper.drive(speed * dx / dist, speed * dy / dist, dist / speed,
                     sim::match_scenario::kRouteAccel);
      }
      const double miss = distance(target, *helper.truth);
      sc.log("AMCL ingress waypoint (" + fixed(target[0]) + ", " +
             fixed(target[1]) + "): truth miss=" + fixed(miss) + " m");
      if (miss > 0.03) {
        sc.result(false, "AMCL ingress did not reach its waypoint within 0.03 m");
        return false;
      }
    }
    helper.set_params("/pose_emulator/set_parameters", *helper.ingress_params);
    helper.trigger("/pose_emulator/reset");
    helper.ingress_params.reset();
  }
  return ok;
}
void reposition(Helper &helper) {
  helper.drive(0.0, options.speed, kLoopSide / 2 / options.speed);
  helper.drive(-options.speed, 0.0, kLoopSide / 2 / options.speed);
}
std::optional<double> truth_error(Helper &helper) {
  const auto root = helper.root();
  return root && helper.truth
             ? std::optional<double>(distance(*root, *helper.truth))
             : std::nullopt;
}
// Before any fault: an estimate already off truth means the two are in different frames.
bool starts_on_truth(Scenario &sc, Helper &helper) {
  constexpr double kMaxStartError = 0.25;
  const auto error = truth_error(helper);
  sc.log("truth error before driving = " + (error ? fixed(*error) + " m" : "unavailable"));
  if (!error || *error > kMaxStartError) {
    sc.result(false, "the estimate does not start on ground truth (limit " +
                         fixed(kMaxStartError, 2) + " m): frame mismatch or failed startup");
    return false;
  }
  return true;
}
bool correction_ready(Scenario &sc, Helper &helper, std::optional<Pose> &p) {
  p = helper.wait_correction(45.0);
  if (!p) {
    sc.result(false, helper.parent + "->" + helper.child +
                         " never became available within 45s");
    return false;
  }
  return starts_on_truth(sc, helper);
}
bool truth_scored() {
  return options.backend == "none" || options.backend == "mapping";
}
void baseline(Scenario &sc) {
  auto stack = run_stack(false);
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) {
    return;
  }
  std::optional<Pose> p;
  if (!correction_ready(sc, helper, p)) {
    return;
  }
  const auto edge = helper.parent + "->" + helper.child;
  const double mag = std::hypot((*p)[0], (*p)[1]);
  sc.log(edge + " = (x=" + fixed((*p)[0]) + ", y=" + fixed((*p)[1]) +
         ", yaw=" + fixed((*p)[2]) + "), |xy|=" + fixed(mag) + " m");
  helper.spin_for(10.0);
  const auto second = helper.wait_correction(5.0).value_or(*p);
  const double drift = distance(xy(second), xy(*p));
  sc.log("after +10s: " + edge + " = (x=" + fixed(second[0]) +
         ", y=" + fixed(second[1]) +
         "), drift from first sample = " + fixed(drift) + " m");
  const auto errors = log_errors(stack->log_text());
  for (size_t i = 0; i < std::min<size_t>(10, errors.size()); ++i) {
    sc.log("log error: " + errors[i]);
  }
  sc.result(drift < 0.05 && errors.empty(),
            edge + " drift over 10s = " + fixed(drift) +
                " m (threshold 0.05 m; absolute offset " + fixed(mag) +
                " m is expected/normal, see note above), log_errors=" +
                std::to_string(errors.size()));
}
void noise_correction(Scenario &sc) {
  auto stack = run_stack(true);
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) {
    return;
  }
  std::optional<Pose> p;
  if (!correction_ready(sc, helper, p)) {
    return;
  }
  reposition(helper);
  sc.log("repositioned to the loop's start corner (-x, +y) before "
         "tracing it");
  const auto edge = helper.parent + "->" + helper.child,
             metric = truth_scored() ? "truth error" : "|" + edge + " xy|";
  std::vector<double> samples, errors_m;
  const int scans_before = helper.scan_count;
  const double t0 = helper.now_s();
  size_t i = 0;
  while (helper.now_s() - t0 < 30.0) {
    const auto leg = loop_legs()[i++ % 4];
    helper.drive(leg[0], leg[1], leg[2]);
    const auto p_now = helper.correction();
    const auto truth = truth_error(helper);
    if (truth) errors_m.push_back(*truth);
    const auto mag =
        truth_scored()
            ? truth
            : (p_now
                   ? std::optional<double>(std::hypot((*p_now)[0], (*p_now)[1]))
                   : std::nullopt);
    if (mag) {
      samples.push_back(*mag);
      sc.log("t=" + elapsed(helper.now_s() - t0) + "s  " + metric + "=" +
             fixed(*mag) + " m" +
             (truth && !truth_scored() ? "  ground_truth_error=" + fixed(*truth) + " m" : ""));
    }
  }
  if (const auto stall = helper.stalled(t0, scans_before); !stall.empty()) {
    sc.result(false, stall);
    return;
  }
  if (samples.size() < 3 || errors_m.size() < 3) {
    sc.result(false, "too few " + metric + " samples (" +
                         std::to_string(samples.size()) +
                         ") to assess boundedness");
    return;
  }
  const auto half =
      samples.begin() + static_cast<ptrdiff_t>(samples.size() / 2);
  const double first = *std::max_element(samples.begin(), half),
               second = *std::max_element(half, samples.end()),
               max_mag = *std::max_element(samples.begin(), samples.end()),
               growth = second / std::max(first, 1e-6);
  const auto errors = log_errors(stack->log_text());
  // Growth alone passes a constant error of any size.
  const double worst = *std::max_element(errors_m.begin(), errors_m.end());
  sc.result(
      growth < 2.0 && worst < kMaxDelta && errors.empty(),
      "max truth error=" + fixed(worst) + " m (threshold 0.4), max " + metric + "=" +
          fixed(max_mag) + " m, first_half_max=" +
          fixed(first) + ", second_half_max=" + fixed(second) +
          ", growth_ratio=" + fixed(growth, 2) +
          " (threshold 2.0), log_errors=" + std::to_string(errors.size()));
}
void spawn_box(double x = sim::field::kLoopCentre[0],
               double y = sim::field::kLoopCentre[1]) {
  const std::string name = "unmapped_test_obstacle";
  const std::string sdf =
      "<sdf version=\"1.6\"><model name=\"" + name +
      "\"><static>true</static><pose>0 0 0.4 0 0 0</pose><link "
      "name=\"link\"><collision name=\"collision\"><geometry><box><size>0.3 "
      "0.3 0.8</size></box></geometry></collision><visual "
      "name=\"visual\"><geometry><box><size>0.3 0.3 "
      "0.8</size></box></geometry><material><ambient>0.1 0.1 0.8 "
      "1</ambient><diffuse>0.1 0.1 0.8 "
      "1</diffuse></material></visual></link></model></sdf>";
  if (!sim::gazebo::spawn_model(name, sdf, x, y, 0.4)) {
    throw std::runtime_error("spawning obstacle '" + name + "' failed");
  }
  spawned.push_back(name);
}
// Keep the actors' metre-scale escape ends outside the smaller drive loop.
const std::vector<double> kActorPaths{-0.2, -0.4, -2.1, -0.4, -0.4, 0.2,
                                     -0.4, 2.3,  0.2,  0.4,  2.1, 0.4};
// Translate scaled loop-relative x/y pairs to a world-frame ROS list.
std::string loop_points(const std::vector<double> &unit, double scale) {
  std::string out = "[";
  for (size_t i = 0; i < unit.size(); ++i) {
    out += (i ? ", " : "") + fixed(sim::field::kLoopCentre[i % 2] + scale * unit[i]);
  }
  return out + "]";
}
bool start_actor(Helper &helper) {
  stop_actor();
  for (int i = 0; i < 3; ++i) {
    spawned.push_back("moving_actor_" + std::to_string(i));
  }
  ++actor_runs;
  actor_tree = std::make_unique<sim::LaunchTree>(
      "actor_driver",
      std::vector<std::string>{
          "ros2", "run", "sim", "actor_driver", "--ros-args", "-p",
          "use_sim_time:=true", "-p", "count:=3", "-p",
          "name_prefix:=moving_actor", "-p",
          "route:=" + loop_points({-1, 1, -1, -1, 1, -1, 1, 1}, kLoopSide / 2), "-p",
          "paths:=" + loop_points(kActorPaths, 1.0), "-p",
          "route_speed:=" + fixed(options.speed, 1)},
      std::string(kLogDir) + "/actor_driver_" + std::to_string(actor_runs) + ".log");
  const auto end = Clock::now() + std::chrono::seconds(60);
  while (Clock::now() < end) {
    if (actor_tree->read_log().find("all 3 actors spawned") !=
        std::string::npos) {
      return true;
    }
    if (!actor_tree->alive()) {
      return false;
    }
    helper.spin_wall(0.5);
  }
  return false;
}
void cornering(Scenario &sc, const std::string &obstacle, double accel = -1.0) {
  auto stack = run_stack(false, {rclcpp::Parameter("odom_slip_ratio", 0.15)});
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) {
    return;
  }
  std::optional<Pose> p;
  if (!correction_ready(sc, helper, p)) {
    return;
  }
  const auto edge = helper.parent + "->" + helper.child;
  sc.log(edge + " before loop start = " + pose_string(*p));
  const int scans_before = helper.scan_count;
  reposition(helper);
  sc.log("repositioned to the loop's start corner (-x, +y) before tracing "
         "its perimeter");
  if (obstacle == "box") {
    spawn_box();
    sc.log("spawned 0.3x0.3x0.8m box obstacle at the loop centre (not present in "
           "the saved map) -- at the center of the loop this scenario is about "
           "to drive, see OBSTACLE_LOOP_LEGS");
  }
  if (obstacle == "actors") {
    if (!start_actor(helper)) {
      sc.result(false,
                "actor_driver did not spawn its actors; see actor_driver_" +
                    std::to_string(actor_runs) + ".log");
      return;
    }
    sc.log("actor_driver spawned 3 moving boxes crossing the loop");
  }
  const auto metric =
      truth_scored() ? "truth error" : "|" + edge + " - pre-loop " + edge + "|";
  std::vector<double> samples, errors_m;
  helper.reset_yaw_range();
  const double t0 = helper.now_s();
  size_t i = 0;
  while (helper.now_s() - t0 < 30.0) {
    const auto leg = loop_legs()[i++ % 4];
    helper.drive(leg[0], leg[1], leg[2], accel);
    helper.spin_for(1.0);
    const auto now = helper.correction();
    const auto truth = truth_error(helper);
    if (truth) errors_m.push_back(*truth);
    const auto delta =
        truth_scored()
            ? truth
            : (now ? std::optional<double>(distance(xy(*now), xy(*p)))
                   : std::nullopt);
    if (delta) {
      samples.push_back(*delta);
      sc.log("t=" + elapsed(helper.now_s() - t0) + "s  " + metric + "=" +
             fixed(*delta) + " m" +
             (truth && !truth_scored() ? "  ground_truth_error=" + fixed(*truth) + " m" : ""));
    }
  }
  sc.log("over the loop, every message: " + helper.yaw_ranges());
  if (samples.size() < 3 || errors_m.size() < 3) {
    sc.result(false, "too few " + metric + " samples (" +
                         std::to_string(samples.size()) +
                         ") to assess boundedness");
    return;
  }
  if (const auto stall = helper.stalled(t0, scans_before); !stall.empty()) {
    sc.result(false, stall + " (cornering loop)");
    return;
  }
  if (obstacle == "actors" && (!actor_tree || !actor_tree->alive())) {
    sc.result(false, "actor_driver exited mid-loop; see actor_driver_" +
                         std::to_string(actor_runs) + ".log");
    return;
  }
  const double maximum = *std::max_element(samples.begin(), samples.end());
  auto errors = log_errors(stack->log_text());
  if (obstacle == "actors") {
    const auto more = log_errors(actor_tree->read_log());
    errors.insert(errors.end(), more.begin(), more.end());
  }
  const std::string note = obstacle == "box"      ? " past the obstacle"
                           : obstacle == "actors" ? " among moving actors"
                                                  : "";
  // A correction that never moves scores a perfect `metric`, however lost the robot is.
  const double worst = *std::max_element(errors_m.begin(), errors_m.end());
  sc.result(
      maximum < kMaxDelta && worst < kMaxDelta && errors.empty(),
      "max truth error = " + fixed(worst) + " m, max " + metric + " = " + fixed(maximum) +
          " m over 30s driving the cornering loop" + note +
          " (threshold 0.4 m), log_errors=" + std::to_string(errors.size()));
}
void jerk_with_motion(Scenario &sc) {
  if (options.backend == "none") {
    sc.skipped = true;
    sc.details.push_back("no map layer under test (backend none); jerk "
                         "response is not characterized");
    std::cout << "  [SKIP] jerk_with_motion: " << sc.details.back()
              << std::endl;
    return;
  }
  auto stack =
      run_stack(false, {rclcpp::Parameter("odom_jerk_stddev", 0.24),
                        rclcpp::Parameter("odom_jerk_bias_enabled", true),
                        rclcpp::Parameter("odom_jerk_bias_x", sim::field::kLoopCentre[0]),
                        rclcpp::Parameter("odom_jerk_bias_y", sim::field::kLoopCentre[1])});
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) {
    return;
  }
  reposition(helper);
  sc.log("repositioned to the loop's start corner (-x, +y) before "
         "tracing it");
  const double t0 = helper.now_s();
  const int scans_before = helper.scan_count;
  int passed = 0;
  std::string summary;
  const auto edge = helper.parent + "->" + helper.child;
  for (int trial = 1; trial <= 8; ++trial) {
    sc.log("--- trial " + std::to_string(trial) + "/8 ---");
    const auto before = helper.wait_correction(45.0);
    if (!before) {
      summary += (summary.empty() ? "" : "; ") + std::string("trial ") +
                 std::to_string(trial) + ": " + edge +
                 " never became available within 45s";
      continue;
    }
    sc.log(edge + " before jerk = " + pose_string(*before));
    helper.reset_posture();
    const auto response = helper.trigger("/pose_emulator/trigger_jerk");
    const auto dx_start = response.find("dx="), dy_start = response.find("dy=");
    if (dx_start == std::string::npos || dy_start == std::string::npos) {
      // The robot was not moved, so there is nothing to score.
      summary += (summary.empty() ? "" : "; ") + std::string("trial ") +
                 std::to_string(trial) + ": " + response;
      continue;
    }
    const double dx = std::stod(response.substr(dx_start + 3, dy_start - dx_start - 3));
    const double dy = std::stod(response.substr(dy_start + 3));
    const double magnitude = std::hypot(dx, dy);
    sc.log("trigger_jerk called, actual applied (dx, dy) = (" + fixed(dx) +
           ", " + fixed(dy) + "), |jerk| = " + fixed(magnitude) + " m");
    // A fixed corner: `truth` can still be the sample from before the teleport, and a
    // target computed from it ends one jerk outside the loop, against the Central Wall.
    const Point corner = loop_corner(static_cast<size_t>(trial - 1));
    helper.drive_to(corner, 4.0, options.accel);
    const auto p = helper.correction(5.0);
    const double delta = p ? distance(xy(*p), xy(*before)) : 0.0;
    if (p) {
      sc.log(edge + " after driving to next corner: " + pose_string(*p) +
             " (|" + edge + " - pre-jerk " + edge + "|=" + fixed(delta) +
             " m)");
    } else {
      sc.log(edge + " unavailable after driving to next corner");
    }
    // The size of the correction says nothing about where it put the robot. As in the
    // cornering loop, let scan and TF settle before scoring against truth.
    const auto moving_error = truth_error(helper);
    helper.spin_for(1.0);
    const auto error = truth_error(helper);
    sc.log("corner (" + fixed(corner[0], 2) + ", " + fixed(corner[1], 2) + ") missed by " +
           fixed(distance(corner, *helper.truth), 3) + " m, " + helper.posture_summary());
    sc.log("truth error on arrival " + (moving_error ? fixed(*moving_error) : "None") +
           " m, after 1 s " + (error ? fixed(*error) : "None") + " m");
    const double limit = sim::drift::jerk_limit(magnitude);
    if (error && *error < limit) {
      ++passed;
    }
    summary += (summary.empty() ? "" : "; ") + std::string("trial ") +
               std::to_string(trial) + ": truth error " +
               (error ? fixed(*error) : std::string("unavailable")) + " m after one leg and 1 s (limit " +
               fixed(limit) + " m for a " + fixed(magnitude) + " m jerk), " + edge + " moved " +
               fixed(delta) + " m";
  }
  sc.log("--- extra lap around the square after all 8 trials ---");
  for (const auto &leg : loop_legs()) {
    helper.drive(leg[0], leg[1], leg[2]);
  }
  const auto p = helper.correction(5.0);
  sc.log(edge + " after extra lap = " + (p ? pose_string(*p) : "None"));
  if (const auto stall = helper.stalled(t0, scans_before); !stall.empty()) {
    sc.result(false, stall);
    return;
  }
  const auto errors = log_errors(stack->log_text());
  sc.result(
      passed == 8 && errors.empty(),
      std::to_string(passed) + "/8 trials passed -- " + summary +
          " -- plus one extra closing lap around the square -- log_errors=" +
          std::to_string(errors.size()));
}
void odom_stuck(Scenario &sc) {
  auto stack = run_stack(false);
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) {
    return;
  }
  std::optional<Pose> p;
  if (!correction_ready(sc, helper, p)) {
    return;
  }
  const auto edge = helper.parent + "->" + helper.child;
  sc.log(edge + " before trigger = " + pose_string(*p));
  reposition(helper);
  sc.log("repositioned to the loop's start corner (-x, +y) before "
         "tracing it");
  if (options.backend == "mapping") {
    for (int i = 0; i < 8; ++i) {
      const auto leg = loop_legs()[static_cast<size_t>(i) % 4];
      helper.drive(leg[0], leg[1], leg[2]);
      helper.spin_for(1.0);
    }
    sc.log("mapping window: 2 laps before the trigger");
  }
  helper.trigger("/pose_emulator/trigger_odom_stuck");
  sc.log("triggered odom_stuck: /dji_serial_bridge/pose now pinned at (0, 0)");
  helper.reset_yaw_range();
  const int scans_before = helper.scan_count;
  const double t0 = helper.now_s();
  size_t i = 0;
  std::vector<Pose> samples;
  while (helper.now_s() - t0 < 30.0) {
    const auto leg = loop_legs()[i++ % 4];
    helper.drive(leg[0], leg[1], leg[2]);
    const auto p_now = helper.correction();
    if (p_now) {
      samples.push_back(*p_now);
      const auto truth = truth_error(helper);
      const auto odom = helper.transform("nav_odom", "root", 0.0);
      std::string detail =
          truth ? "  ground_truth_error=" + fixed(*truth) + " m" : "";
      if (odom && helper.truth) {
        detail += "  nav_odom->root=(" + fixed((*odom)[0], 3) + ", " +
                  fixed((*odom)[1], 3) + ")  truth=(" +
                  fixed((*helper.truth)[0]) + ", " + fixed((*helper.truth)[1]) +
                  ")  true_yaw=" + fixed(helper.truth_yaw * 180 / kPi, 2) +
                  " deg";
      }
      sc.log("t=" + elapsed(helper.now_s() - t0) + "s  " + edge +
             " = (x=" + fixed((*p_now)[0]) + ", y=" + fixed((*p_now)[1]) +
             ", yaw=" + fixed((*p_now)[2]) + ")" + detail);
    }
  }
  sc.log("after odom_stuck, every message: " + helper.yaw_ranges());
  if (samples.size() < 3) {
    sc.result(false, "too few " + edge + " samples (" +
                         std::to_string(samples.size()) +
                         ") to assess liveness");
    return;
  }
  if (const auto stall = helper.stalled(t0, scans_before); !stall.empty()) {
    sc.result(false, stall + " (after odom went stuck)");
    return;
  }
  double spread = 0;
  for (size_t j = 0; j < samples.size(); ++j) {
    for (size_t k = j + 1; k < samples.size(); ++k) {
      spread = std::max(spread, distance(xy(samples[j]), xy(samples[k])));
    }
  }
  const auto errors = log_errors(stack->log_text());
  sc.result(spread >= 0.01 && errors.empty(),
            "max pairwise " + edge +
                " spread over 30s after odom_stuck = " + fixed(spread) +
                " m (threshold 0.01 m -- proves the backend is still "
                "attempting corrections, not latched), log_errors=" +
                std::to_string(errors.size()));
}
void scan_degraded(Scenario &sc) {
  auto stack = run_stack(false, {rclcpp::Parameter("odom_slip_ratio", 0.15)});
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) {
    return;
  }
  if (!helper.wait_correction(45.0)) {
    sc.result(false, "correction TF never became available within 45s");
    return;
  }
  if (!starts_on_truth(sc, helper)) {
    return;
  }
  std::string phase = "before";
  std::map<std::pair<std::string, std::string>, int> grades;
  auto quality =
      helper.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/scan_odom/quality", 50,
          [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
            for (const auto &status : msg->status) {
              std::string tier = "?";
              for (const auto &value : status.values) {
                if (value.key == "tier") {
                  tier = value.value;
                  break;
                }
              }
              ++grades[{phase, tier}];
            }
          });
  auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  request->names = {"blind_angle_start", "blind_angle_end"};
  const auto original = helper.call<rcl_interfaces::srv::GetParameters>(
      "/lidar_self_filter/get_parameters", request);
  std::vector<rclcpp::Parameter> original_sector;
  for (size_t i = 0; i < request->names.size(); ++i) {
    rcl_interfaces::msg::Parameter param;
    param.name = request->names[i];
    param.value = original->values.at(i);
    original_sector.push_back(rclcpp::Parameter::from_parameter_msg(param));
  }
  const auto restore_sector = [&] {
    helper.set_params("/lidar_self_filter/set_parameters", original_sector);
  };
  const auto sector = [&](double start, double end) {
    helper.set_params("/lidar_self_filter/set_parameters",
                      {rclcpp::Parameter("blind_angle_start", start),
                       rclcpp::Parameter("blind_angle_end", end)});
  };
  reposition(helper);
  std::vector<std::pair<std::string, double>> samples;
  const auto leg = [&](int i, const std::string &label) {
    const auto value = loop_legs()[static_cast<size_t>(i) % 4];
    helper.drive(value[0], value[1], value[2]);
    helper.spin_for(1.0);
    const auto err = truth_error(helper);
    if (err) {
      samples.emplace_back(label, *err);
      std::ostringstream out;
      out << std::left << std::setw(6) << label << " leg " << i
          << ": truth error " << fixed(*err) << " m";
      sc.log(out.str());
    }
  };
  bool blanked = false;
  try {
    for (int i = 0; i < 4; ++i) {
      leg(i, "before");
    }
    phase = "during";
    sector(0.5, 0.5 + 300.0 * kPi / 180.0);
    blanked = true;
    sc.log("blanked /scan outside a 60 deg arc");
    for (int i = 4; i < 6; ++i) {
      leg(i, "during");
    }
    restore_sector();
    blanked = false;
    phase = "after";
    for (int i = 6; i < 14; ++i) {
      leg(i, "after");
    }
  } catch (...) {
    if (blanked) {
      try {
        restore_sector();
      } catch (...) {
      }
    }
    throw;
  }
  std::string grade_text;
  for (const auto &item : grades) {
    grade_text += (grade_text.empty() ? "" : ", ") + item.first.first + "/" +
                  item.first.second + "=" + std::to_string(item.second);
  }
  sc.log("/scan_odom/quality grades: " + grade_text);
  if (samples.size() < 10) {
    sc.result(false, "too few truth-error samples (" +
                         std::to_string(samples.size()) + ")");
    return;
  }
  std::vector<std::pair<std::string, double>> worst;
  for (const auto &sample : samples) {
    auto found =
        std::find_if(worst.begin(), worst.end(), [&](const auto &value) {
          return value.first == sample.first;
        });
    if (found == worst.end()) {
      worst.push_back(sample);
    } else {
      found->second = std::max(found->second, sample.second);
    }
  }
  bool ok = true;
  std::string text;
  for (const auto &item : worst) {
    const double limit = item.first == "during" ? 0.5 : kMaxDelta;
    ok = ok && item.second < limit;
    text += (text.empty() ? "" : ", ") + item.first + " " + fixed(item.second) +
            " m (< " + fixed(limit, 1) + ")";
  }
  const auto errors = log_errors(stack->log_text());
  sc.result(ok && errors.empty(), "max truth error " + text + ", log_errors=" +
                                      std::to_string(errors.size()));
}
// Opt-in: the MCB reboots mid-leg, so /odom goes silent and restarts at zero. Scores
// rf2o's own displacement against truth; what AMCL and the relay do then is only logged.
void reboot_after_silence(Scenario &sc, double silence_s) {
  constexpr double kSpeed = 2.0, kLimit = 0.20;
  auto stack = run_stack(false);
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) return;
  std::optional<Pose> correction;
  if (!correction_ready(sc, helper, correction)) return;
  reposition(helper);
  helper.spin_for(1.0);
  helper.set_params("/pose_emulator/set_parameters",
                    {rclcpp::Parameter("odom_reboot_silence_s", silence_s)});
  struct Sample { double t; Point p; };
  std::vector<Sample> truth, scan, odom;
  const auto record = [&](const char *topic, std::vector<Sample> &out) {
    return helper.create_subscription<nav_msgs::msg::Odometry>(
        topic, 200, [&out](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          out.push_back({rclcpp::Time(msg->header.stamp).seconds(),
                         {msg->pose.pose.position.x, msg->pose.pose.position.y}});
        });
  };
  const auto truth_sub = record("/sim/raw_odom", truth);
  const auto scan_sub = record("/scan_odom", scan);
  const auto odom_sub = record("/odom", odom);
  const auto reboot = helper.create_client<std_srvs::srv::Trigger>("/pose_emulator/trigger_reboot");
  if (!reboot->wait_for_service(std::chrono::seconds(10))) {
    sc.result(false, "/pose_emulator/trigger_reboot not available");
    return;
  }
  helper.spin_for(0.5);
  if (!helper.truth || scan.empty() || truth.empty() || odom.empty()) {
    sc.result(false, "missing truth, /scan_odom or /odom");
    return;
  }
  const Sample scan_start = scan.back();
  const Point start = *helper.truth;
  bool asked = false;
  // 0.6 m into the first leg, while drive() is still commanding full speed.
  const auto trigger_sub = helper.create_subscription<nav_msgs::msg::Odometry>(
      "/sim/raw_odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr) {
        if (asked || !helper.truth || distance(*helper.truth, start) < 0.6) return;
        asked = true;
        reboot->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
      });
  for (int i = 0; i < 6; ++i) {
    const auto leg = loop_legs()[static_cast<size_t>(i) % 4];
    helper.drive(leg[0] * kSpeed / options.speed, leg[1] * kSpeed / options.speed,
                 kLoopSide / kSpeed);
  }
  helper.spin_for(1.0);
  // The restart: the largest /odom step, which must span the silence to be the fault.
  double back = -1.0, step = 0.0, silence = 0.0;
  for (size_t i = 1; i < odom.size(); ++i) {
    const double moved = distance(odom[i].p, odom[i - 1].p);
    if (moved > step) {
      step = moved;
      back = odom[i].t;
      silence = odom[i].t - odom[i - 1].t;
    }
  }
  const auto truth_at = [&](double t) -> std::optional<Point> {
    const auto after = std::lower_bound(truth.begin(), truth.end(), t,
        [](const Sample &s, double value) { return s.t < value; });
    if (after == truth.end() || after == truth.begin()) return std::nullopt;
    const auto before = after - 1;
    const double f = (t - before->t) / (after->t - before->t);
    return Point{before->p[0] + f * (after->p[0] - before->p[0]),
                 before->p[1] + f * (after->p[1] - before->p[1])};
  };
  const auto origin = truth_at(scan_start.t);
  double before = 0.0, worst = 0.0, last = NAN, end = 0.0;
  int scored = 0;
  for (const auto &s : scan) {
    const auto t = truth_at(s.t);
    if (!origin || !t || s.t < scan_start.t) continue;
    const double miss = std::hypot((s.p[0] - scan_start.p[0]) - ((*t)[0] - (*origin)[0]),
                                   (s.p[1] - scan_start.p[1]) - ((*t)[1] - (*origin)[1]));
    if (s.t < back - silence) {
      before = std::max(before, miss);
    } else if (s.t >= back) {
      worst = std::max(worst, miss);
      last = miss;
      end = s.t;
      ++scored;
    }
  }
  const auto map_error = truth_error(helper);
  sc.log("/odom silent " + fixed(silence, 2) + " s, then stepped " + fixed(step, 2) + " m");
  sc.log("/scan_odom error: before " + fixed(before) + " m, worst after " + fixed(worst) +
         " m, last " + fixed(last) + " m over " + std::to_string(scored) + " scans");
  sc.log("not scored: map->root truth error at the end = " +
         (map_error ? fixed(*map_error) + " m" : "unavailable") + ", log_errors=" +
         std::to_string(log_errors(stack->log_text()).size()));
  const bool faulted = asked && step > 2.0 && silence >= silence_s;
  sc.result(faulted && scored >= 20 && end - back > 2.0 && last < kLimit,
            std::string(faulted ? "" : "the reboot was not reproduced; ") +
                "/scan_odom missed truth's displacement by " + fixed(last) + " m after a reboot at " +
                fixed(kSpeed, 1) + " m/s and " + fixed(silence_s, 1) + " s silent (limit " +
                fixed(kLimit, 2) + " m)");
}
void reboot_while_driving(Scenario &sc) {
  if (!options.rf2o || options.backend != "amcl") {
    sc.result(false, "reboot_while_driving requires use_rf2o:=true backend:=amcl");
    return;
  }
  // The shorter silence is the harder case: the step then reads as a speed no match can correct.
  bool passed = true;
  for (const double silence_s : {0.3, 1.0}) {
    reboot_after_silence(sc, silence_s);
    passed = passed && sc.passed;
  }
  sc.passed = passed;
}
struct Stats {
  double mean, rms, maximum;
};
Stats stats(const std::vector<double> &samples) {
  const double mean =
      std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size();
  double square = 0;
  for (double value : samples) {
    square += value * value;
  }
  return {mean, std::sqrt(square / samples.size()),
          *std::max_element(samples.begin(), samples.end())};
}
// A parked robot shoved 4 cm with its wheels held (odom_slip_ratio 1: /odom
// reads still): the map pose follows the shove. Guards rf2o's reference
// scans, which anchor a parked pose, against hiding a shove. Either
// way the still wheel prior reads it a little short (README).
void parked_push(Scenario &sc) {
  auto stack = run_stack(false, {rclcpp::Parameter("odom_slip_ratio", 0.0)});
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) {
    return;
  }
  // Use the northern straight's midpoint for the centimetre-scale fixture.
  // Enable held-wheel slip only after driving there with healthy odometry.
  helper.drive(0.0, options.speed, kLoopSide / 2 / options.speed);
  helper.set_params("/pose_emulator/set_parameters",
                    {rclcpp::Parameter("odom_slip_ratio", 1.0)});
  helper.trigger("/pose_emulator/reset");
  std::optional<Pose> p;
  if (!correction_ready(sc, helper, p)) {
    return;
  }
  std::optional<Point> scan_pose;
  bool pushing = false;
  int scan_matches = 0, failed_matches = 0;
  auto scan_odom = helper.create_subscription<nav_msgs::msg::Odometry>(
      "/scan_odom", 50, [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        scan_pose = Point{msg->pose.pose.position.x, msg->pose.pose.position.y};
      });
  auto quality = helper.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/scan_odom/quality", 50,
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        if (!pushing) return;
        for (const auto &status : msg->status) {
          std::string tier, increment;
          for (const auto &value : status.values) {
            if (value.key == "tier") tier = value.value;
            if (value.key == "increment") increment = value.value;
          }
          if (tier == "failed") ++failed_matches;
          if ((tier == "good" || tier == "degraded") && increment == "scan") ++scan_matches;
        }
      });
  helper.spin_for(20.0);
  const auto scan0 = scan_pose;
  pushing = true;
  const auto root0 = helper.root();
  const auto truth0 = helper.truth;
  // Open loop: drive() stops within 3 cm of its target.
  geometry_msgs::msg::Twist push;
  push.linear.x = 0.01;
  const double end = helper.now_s() + 4.0;
  while (helper.now_s() < end) {
    helper.command->publish(push);
    helper.spin_for(0.1);
  }
  helper.command->publish(geometry_msgs::msg::Twist{});
  helper.spin_for(5.0);
  pushing = false;
  const auto scan1 = scan_pose;
  const auto root1 = helper.root();
  const auto truth1 = helper.truth;
  if (!root0 || !root1 || !truth0 || !truth1) {
    sc.result(false, "no map->root or ground truth around the shove");
    return;
  }
  const Point est{(*root1)[0] - (*root0)[0], (*root1)[1] - (*root0)[1]};
  const Point tru{(*truth1)[0] - (*truth0)[0], (*truth1)[1] - (*truth0)[1]};
  const double moved = std::hypot(tru[0], tru[1]);
  const double miss = distance(est, tru);
  sc.log("shove: truth moved (" + fixed(tru[0]) + ", " + fixed(tru[1]) +
         "), map->root moved (" + fixed(est[0]) + ", " + fixed(est[1]) + ")");
  const Point scan_delta = scan0 && scan1
      ? Point{(*scan1)[0] - (*scan0)[0], (*scan1)[1] - (*scan0)[1]}
      : Point{NAN, NAN};
  const double scan_miss = distance(scan_delta, tru);
  const bool scan_ok = !options.rf2o ||
      (scan0 && scan1 && scan_miss < 0.015 && scan_matches > 0 && failed_matches == 0);
  sc.log("/scan_odom moved (" + fixed(scan_delta[0]) + ", " + fixed(scan_delta[1]) +
         "), miss=" + fixed(scan_miss) + ", scan matches=" + std::to_string(scan_matches) +
         ", failed=" + std::to_string(failed_matches));
  const auto errors = log_errors(stack->log_text());
  sc.result(moved > 0.025 && moved < 0.05 && miss < 0.015 && scan_ok && errors.empty(),
            "truth moved " + fixed(moved) + " m (want 0.025-0.05), estimate missed by " +
                fixed(miss) + " m (threshold 0.015), scan_ok=" +
                (scan_ok ? "true" : "false") + ", log_errors=" +
                std::to_string(errors.size()));
}
// Exercise reference ageing with a live scan disturbance and head patrol,
// then prove that a still wheel prior cannot hide a real shove.
void long_park_patrol(Scenario &sc) {
  if (!options.rf2o) {
    sc.result(false, "long_park_patrol requires use_rf2o:=true");
    return;
  }
  auto stack = run_stack(false, {rclcpp::Parameter("odom_slip_ratio", 1.0)});
  auto &helper = *stack->helper;
  if (!ready(sc, helper)) return;
  std::optional<Pose> correction;
  if (!correction_ready(sc, helper, correction)) return;
  auto head = helper.create_publisher<std_msgs::msg::Float64>("/head_pan_cmd", 10);
  struct ResetCommands {
    Helper &helper;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr head;
    ~ResetCommands() {
      helper.command->publish(geometry_msgs::msg::Twist{});
      head->publish(std_msgs::msg::Float64{});
    }
  } reset{helper, head};
  spawn_box(-1.5, -2.0);
  std::optional<Point> scan_pose, previous;
  double first_stamp = 0.0, last_stamp = 0.0, latest_stamp = 0.0;
  double max_gap = 0.0, max_step = 0.0;
  int park_samples = 0, scan_matches = 0, failed_matches = 0;
  bool parking = false, pushing = false, valid = true;
  auto scan_odom = helper.create_subscription<nav_msgs::msg::Odometry>(
      "/scan_odom", 100, [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const Point p{msg->pose.pose.position.x, msg->pose.pose.position.y};
        const double stamp = rclcpp::Time(msg->header.stamp).seconds();
        valid = valid && std::isfinite(p[0]) && std::isfinite(p[1]) &&
                std::isfinite(stamp);
        if (parking) {
          if (!previous) first_stamp = stamp;
          if (previous) {
            max_step = std::max(max_step, distance(*previous, p));
            max_gap = std::max(max_gap, stamp - last_stamp);
            valid = valid && stamp > last_stamp;
          }
          ++park_samples;
          previous = p;
          last_stamp = stamp;
        }
        scan_pose = p;
        latest_stamp = stamp;
      });
  auto quality = helper.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/scan_odom/quality", 100,
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        if (!parking && !pushing) return;
        for (const auto &status : msg->status) {
          std::string tier, increment;
          for (const auto &value : status.values) {
            if (value.key == "tier") tier = value.value;
            if (value.key == "increment") increment = value.value;
          }
          if (tier == "failed") ++failed_matches;
          if ((tier == "good" || tier == "degraded") && increment == "scan")
            ++scan_matches;
        }
      });
  helper.spin_for(2.0);
  if (!helper.truth || !scan_pose || !helper.head_yaw) {
    sc.result(false, "missing truth, /scan_odom or head joint state");
    return;
  }
  const Point parked_truth = *helper.truth;
  const Point parked_scan = *scan_pose;
  const auto parked_root = helper.root();
  if (!parked_root) {
    sc.result(false, "missing localization at park start");
    return;
  }
  double max_truth_motion = 0.0, max_scan_drift = 0.0, max_root_drift = 0.0;
  int head_extremes = 0, last_extreme = 0, crossings = 0, last_side = -1;
  helper.reset_yaw_range();
  parking = true;
  const double start = helper.now_s();
  const auto wall_end = Clock::now() + std::chrono::seconds(600);
  const auto patrol = [&](double t) {
    std_msgs::msg::Float64 command;
    command.data = 0.8 * std::sin(2.0 * kPi * t / 12.0);
    head->publish(command);
    // Cross the forward scan at 2 m range, safely outside the chassis.
    const double phase = std::fmod(t * 0.5, 6.0);
    const double x = phase < 3.0 ? -1.5 + phase : 4.5 - phase;
    if (!sim::gazebo::set_model_pose("unmapped_test_obstacle", x, -2.0, 0.4))
      throw std::runtime_error("patrol obstacle set_pose failed");
    const int side = x > 0.5 ? 1 : x < -0.5 ? -1 : 0;
    if (side && side != last_side) {
      ++crossings;
      last_side = side;
    }
    const int extreme = *helper.head_yaw > 0.6    ? 1
                        : *helper.head_yaw < -0.6 ? -1
                                                  : 0;
    if (extreme && extreme != last_extreme) {
      ++head_extremes;
      last_extreme = extreme;
    }
  };
  while (helper.now_s() - start < 180.0) {
    if (Clock::now() > wall_end)
      throw std::runtime_error(
          "long park failed to complete 180 simulated seconds in 600s wall");
    patrol(helper.now_s() - start);
    helper.command->publish(geometry_msgs::msg::Twist{});
    helper.spin_for(0.1);
    max_truth_motion =
        std::max(max_truth_motion, distance(parked_truth, *helper.truth));
    max_scan_drift = std::max(max_scan_drift, distance(parked_scan, *scan_pose));
    const auto root = helper.root();
    valid = valid && root.has_value();
    if (root) max_root_drift = std::max(max_root_drift, distance(*parked_root, *root));
  }
  parking = false;
  const double park_span = last_stamp - first_stamp;
  valid = valid && helper.now_s() - latest_stamp <= 0.5;
  const auto scan0 = scan_pose;
  const auto root0 = helper.root();
  const Point truth0 = *helper.truth;
  pushing = true;
  const double push_speed = 0.035;
  const double push_duration = 0.04 / push_speed;
  const double push_start = helper.now_s();
  while (helper.now_s() - push_start < push_duration + 10.0) {
    if (Clock::now() > wall_end)
      throw std::runtime_error("long park shove exceeded wall deadline");
    patrol(helper.now_s() - start);
    geometry_msgs::msg::Twist push;
    const double push_remaining = push_duration - (helper.now_s() - push_start);
    if (push_remaining > 0.0) push.linear.x = push_speed;
    helper.command->publish(push);
    helper.spin_for(push_remaining > 0.0 ? std::min(0.1, push_remaining) : 0.1);
  }
  pushing = false;
  valid = valid && helper.now_s() - latest_stamp <= 0.5;
  const auto root1 = helper.root();
  if (!root0 || !root1 || !scan0 || !scan_pose) {
    sc.result(false, "missing localization around the long-park shove");
    return;
  }
  const Point truth_delta{(*helper.truth)[0] - truth0[0],
                          (*helper.truth)[1] - truth0[1]};
  const Point scan_delta{(*scan_pose)[0] - (*scan0)[0],
                         (*scan_pose)[1] - (*scan0)[1]};
  const Point root_delta{(*root1)[0] - (*root0)[0], (*root1)[1] - (*root0)[1]};
  const double moved = distance(truth_delta, Point{});
  const double scan_miss = distance(scan_delta, truth_delta);
  const double root_miss = distance(root_delta, truth_delta);
  sc.log("park: samples=" + std::to_string(park_samples) +
         ", stamp span=" + fixed(park_span) + " s, max step=" + fixed(max_step, 6) +
         " m, max stamp gap=" + fixed(max_gap) +
         " s, truth motion=" + fixed(max_truth_motion) +
         " m, scan/root drift=" + fixed(max_scan_drift) + "/" + fixed(max_root_drift) +
         " m, obstacle crossings=" + std::to_string(crossings) +
         ", alternating head extremes=" + std::to_string(head_extremes) +
         ", " + helper.yaw_ranges());
  sc.log("shove vectors: truth=(" + fixed(truth_delta[0]) + ", " +
         fixed(truth_delta[1]) + "), scan=(" + fixed(scan_delta[0]) + ", " +
         fixed(scan_delta[1]) + "), root=(" + fixed(root_delta[0]) + ", " +
         fixed(root_delta[1]) + ")");
  const auto errors = log_errors(stack->log_text());
  sc.result(valid && park_samples >= 900 && park_span >= 179.0 &&
                max_gap <= 0.5 && max_step <= 0.005 && max_truth_motion <= 0.005 &&
                max_scan_drift <= 0.03 && max_root_drift <= 0.03 &&
                crossings >= 20 && head_extremes >= 20 && moved > 0.025 &&
                moved < 0.05 && scan_miss < 0.01 && root_miss < 0.01 &&
                scan_matches > 0 && failed_matches == 0 && errors.empty(),
            "180s park: step <=0.005m, truth motion <=0.005m, "
            ">=900 samples, span >=179s, gap <=0.5s, scan/root drift <=0.03m; "
            "shove miss scan=" + fixed(scan_miss) + " m, root=" + fixed(root_miss) +
            " m (<0.01), moved=" + fixed(moved) +
            " m (0.025-0.05), scan matches=" + std::to_string(scan_matches) +
            ", failed=" + std::to_string(failed_matches) +
            ", valid=" + (valid ? "true" : "false") +
            ", log_errors=" + std::to_string(errors.size()));
}
Point leg_error(const Point &start, const Point &end, const Point &truth_start,
                const Point &truth_end) {
  const double dx = end[0] - start[0], dy = end[1] - start[1],
               tx = truth_end[0] - truth_start[0],
               ty = truth_end[1] - truth_start[1], length = std::hypot(tx, ty);
  if (length < 1e-6 || std::hypot(dx, dy) < 1e-6) {
    return {NAN, NAN};
  }
  return {std::atan2(tx * dy - ty * dx, tx * dx + ty * dy) * 180 / kPi,
          std::hypot(dx, dy) / length};
}
class DriftSuite : public testing::TestWithParam<std::string> {};
TEST_P(DriftSuite, Scenario) {
  const auto name = GetParam();
  timing::Case timed("test_scenario[" + name + "]");
  std::cout << "\n=== Running scenario: " << name
            << " (backend=" << options.backend
            << ", use_rf2o=" << (options.rf2o ? "True" : "False")
            << ") ===" << std::endl;
  Scenario sc(name);
  try {
    if (name == "baseline") {
      baseline(sc);
    } else if (name == "noise_correction") {
      noise_correction(sc);
    } else if (name == "jerk_with_motion") {
      jerk_with_motion(sc);
    } else if (name == "odom_stuck") {
      odom_stuck(sc);
    } else if (name == "scan_degraded") {
      scan_degraded(sc);
    } else if (name == "parked_push") {
      parked_push(sc);
    } else if (name == "long_park_patrol") {
      long_park_patrol(sc);
    } else if (name == "reboot_while_driving") {
      reboot_while_driving(sc);
    } else {
      cornering(sc,
                name == "drift_correction_obstacle" ? "box"
                : name == "moving_obstacles"        ? "actors"
                                                    : "",
                name == "real_accel" ? 1.2 : -1.0);
    }
  } catch (const std::exception &e) {
    sc.result(false, e.what());
  }
  if (sc.skipped) {
    GTEST_SKIP() << sc.details.back();
  }
  std::string detail;
  for (const auto &line : sc.details) {
    detail += line + '\n';
  }
  EXPECT_TRUE(sc.passed) << name << " (backend=" << options.backend
                         << ", use_rf2o=" << options.rf2o << ") failed:\n"
                         << detail;
}
INSTANTIATE_TEST_SUITE_P(Localization, DriftSuite,
                         testing::ValuesIn(scenario_names),
                         [](const testing::TestParamInfo<std::string> &info) {
                           return info.param;
                         });
TEST(EkfGroundTruth, BeatsRawOdometry) {
  timing::Case timed("test_ekf_beats_raw_odom");
  const bool saved_rf2o = options.rf2o;
  options.rf2o = true;
  auto stack = run_stack(true,
                         {rclcpp::Parameter("odom_drift_stddev", options.drift),
                          rclcpp::Parameter("odom_slip_ratio", options.slip)},
                         "none");
  options.rf2o = saved_rf2o;
  struct StackGuard {
    std::unique_ptr<Stack> &stack;
    ~StackGuard() {
      stack.reset();
      stop_sim();
    }
  } stack_guard{stack};
  auto &helper = *stack->helper;
  auto probe = std::make_shared<rclcpp::Node>(
      "ekf_ground_truth_probe", rclcpp::NodeOptions().parameter_overrides(
                                    {rclcpp::Parameter("use_sim_time", true)}));
  std::mutex mutex;
  std::optional<Point> truth, odom, scan;
  std::optional<double> head;
  const auto save_position = [&](std::optional<Point> &dest,
                                 nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex);
    dest = Point{msg->pose.pose.position.x, msg->pose.pose.position.y};
  };
  const auto truth_sub = probe->create_subscription<nav_msgs::msg::Odometry>(
      "/sim/raw_odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        save_position(truth, msg);
      });
  const auto odom_sub = probe->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        save_position(odom, msg);
      });
  const auto scan_sub = probe->create_subscription<nav_msgs::msg::Odometry>(
      "/scan_odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        save_position(scan, msg);
      });
  const auto joint_sub =
      probe->create_subscription<sensor_msgs::msg::JointState>(
          "/sim/raw_joint_states", 10,
          [&](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
            const auto found =
                std::find(msg->name.begin(), msg->name.end(), "headlink");
            if (found != msg->name.end()) {
              std::lock_guard<std::mutex> lock(mutex);
              head = msg->position.at(
                  static_cast<size_t>(found - msg->name.begin()));
            }
          });
  tf2_ros::Buffer buffer(probe->get_clock());
  tf2_ros::TransformListener listener(buffer);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(probe);
  std::thread thread([&] { executor.spin(); });
  struct SpinGuard {
    rclcpp::Executor &executor;
    std::thread &thread;
    ~SpinGuard() {
      executor.cancel();
      if (thread.joinable()) {
        thread.join();
      }
    }
  } guard{executor, thread};
  const auto sample = [&]() -> std::optional<std::array<Point, 3>> {
    std::optional<Point> truth_copy, odom_copy;
    {
      std::lock_guard<std::mutex> lock(mutex);
      truth_copy = truth;
      odom_copy = odom;
    }
    try {
      const auto tf = buffer.lookupTransform("nav_odom", "root", tf2::TimePointZero,
                                             tf2::durationFromSec(0.5));
      if (truth_copy && odom_copy) {
        return std::array<Point, 3>{
            *truth_copy,
            // Raw POSE boots at zero; compare both estimates in field coordinates.
            Point{(*odom_copy)[0] + sim::field::kLoopCentre[0],
                  (*odom_copy)[1] + sim::field::kLoopCentre[1]},
            Point{tf.transform.translation.x, tf.transform.translation.y}};
      }
    } catch (const tf2::TransformException &) {
    }
    return std::nullopt;
  };
  const auto scan_now = [&] {
    std::lock_guard<std::mutex> lock(mutex);
    return scan;
  };
  Scenario sc("ekf_ground_truth");
  ASSERT_TRUE(ready(sc, helper))
      << "FAIL: stack never reached a healthy /scan rate";
  ASSERT_TRUE(helper.wait_correction(45.0))
      << "FAIL: nav_odom->root never became available within 45s";
  const auto end = Clock::now() + std::chrono::seconds(15);
  while (Clock::now() < end && !sample()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  const auto first = sample();
  ASSERT_TRUE(first) << "FAIL: never got a simultaneous truth/odom/ekf sample";
  std::cout << "initial truth=(" << (*first)[0][0] << ", " << (*first)[0][1]
            << ")  odom=(" << (*first)[1][0] << ", " << (*first)[1][1]
            << ")  ekf=(" << (*first)[2][0] << ", " << (*first)[2][1] << ")"
            << std::endl;
  reposition(helper);
  std::vector<double> odom_errors, ekf_errors;
  std::map<std::string, std::vector<double>> angles;
  const double t0 = helper.now_s();
  size_t i = 0;
  auto previous = sample();
  auto previous_scan = scan_now();
  while (helper.now_s() - t0 < options.seconds) {
    const auto leg = loop_legs()[i++ % 4];
    helper.drive(leg[0], leg[1], leg[2]);
    helper.spin_for(1.0);
    const auto current = sample();
    const auto current_scan = scan_now();
    if (!current) {
      previous.reset();
      previous_scan = current_scan;
      continue;
    }
    if (previous) {
      std::vector<std::tuple<std::string, Point, Point>> sources{
          {"odom", (*previous)[1], (*current)[1]},
          {"ekf", (*previous)[2], (*current)[2]}};
      if (previous_scan && current_scan) {
        sources.insert(sources.begin(),
                       {"scan_odom", *previous_scan, *current_scan});
      }
      std::cout << "  leg (" << std::showpos << std::fixed
                << std::setprecision(1) << leg[0] << ',' << leg[1]
                << std::noshowpos << ") vs truth: ";
      bool comma = false;
      for (const auto &source : sources) {
        const auto error = leg_error(std::get<1>(source), std::get<2>(source),
                                     (*previous)[0], (*current)[0]);
        angles[std::get<0>(source)].push_back(error[0]);
        std::cout << (comma ? ", " : "") << std::get<0>(source) << ' '
                  << std::showpos << std::setw(6) << std::setprecision(1)
                  << error[0] << std::noshowpos << "deg x"
                  << fixed(error[1], 2);
        comma = true;
      }
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (head) {
          std::cout << "  head_yaw=" << std::showpos << std::setprecision(2)
                    << *head << std::noshowpos;
        }
      }
      std::cout << std::endl;
    }
    previous = current;
    previous_scan = current_scan;
    const double e_odom = distance((*current)[1], (*current)[0]),
                 e_ekf = distance((*current)[2], (*current)[0]);
    odom_errors.push_back(e_odom);
    ekf_errors.push_back(e_ekf);
    std::cout << "t=" << elapsed(helper.now_s() - t0) << "s  truth=("
              << fixed((*current)[0][0], 3) << ',' << fixed((*current)[0][1], 3)
              << ")  odom=(" << fixed((*current)[1][0], 3) << ','
              << fixed((*current)[1][1], 3) << ")  ekf=("
              << fixed((*current)[2][0], 3) << ',' << fixed((*current)[2][1], 3)
              << ")  err_odom=" << fixed(e_odom) << "  err_ekf=" << fixed(e_ekf)
              << std::endl;
  }
  ASSERT_GE(odom_errors.size(), 3U)
      << "FAIL: too few samples (" << odom_errors.size() << ")";
  for (const auto &item : angles) {
    std::vector<double> finite;
    for (const auto value : item.second) {
      if (!std::isnan(value)) {
        finite.push_back(std::abs(value));
      }
    }
    if (!finite.empty()) {
      const auto data = stats(finite);
      std::cout << item.first << " leg direction error: mean "
                << fixed(data.mean, 1) << " deg, max " << fixed(data.maximum, 1)
                << " deg over " << finite.size() << " legs" << std::endl;
    }
  }
  const auto raw = stats(odom_errors), fused = stats(ekf_errors);
  const double improvement =
      raw.mean > 0 ? (raw.mean - fused.mean) / raw.mean * 100 : NAN;
  std::cout << "\n=== " << odom_errors.size()
            << " samples, slip_ratio=" << options.slip
            << ", drift_stddev=" << options.drift
            << " ===\nraw /odom   vs truth: mean=" << fixed(raw.mean)
            << " m  rms=" << fixed(raw.rms) << "  max=" << fixed(raw.maximum)
            << "\nekf fused   vs truth: mean=" << fixed(fused.mean)
            << " m  rms=" << fixed(fused.rms)
            << "  max=" << fixed(fused.maximum)
            << "\nEKF improvement over raw /odom: " << std::showpos
            << std::fixed << std::setprecision(1) << improvement
            << std::noshowpos << '%' << std::endl;
  EXPECT_GT(improvement, 0.0)
      << "EKF did not beat raw /odom over " << odom_errors.size()
      << " samples: mean error " << fixed(fused.mean) << " m fused vs "
      << fixed(raw.mean) << " m raw (" << improvement << "%)";
}
void parse_options(int &argc, char **argv) {
  int write = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto value = [&] {
      if (i + 1 >= argc) {
        throw std::invalid_argument("missing value for " + arg);
      }
      return std::string(argv[++i]);
    };
    if (arg == "--suite") {
      options.suite = value();
    } else if (arg == "--backend") {
      options.backend = value();
    } else if (arg == "--scenario") {
      options.scenario = value();
    } else if (arg == "--real-time-factor") {
      options.rtf = value();
    } else if (arg == "--headless") {
      options.gui = false;
    } else if (arg == "--restart-sim") {
      options.restart = true;
    } else if (arg == "--use-rf2o") {
      options.rf2o = true;
    } else if (arg == "--no-use-rf2o") {
      options.rf2o = false;
    } else if (arg == "--speed") {
      options.speed = std::stod(value());
    } else if (arg == "--drive-accel") {
      options.accel = std::stod(value());
    } else if (arg == "--spawn-x") {
      options.spawn_x = std::stod(value());
    } else if (arg == "--spawn-y") {
      options.spawn_y = std::stod(value());
    } else if (arg == "--spawn-yaw-deg") {
      options.spawn_yaw =
          sim::gazebo::kSpawnYaw + std::stod(value()) * kPi / 180;
    } else if (arg == "--ekf-slip-ratio") {
      options.slip = std::stod(value());
    } else if (arg == "--ekf-drift-stddev") {
      options.drift = std::stod(value());
    } else if (arg == "--ekf-seconds") {
      options.seconds = std::stod(value());
    } else if (arg == "--run-on-demand") {
    } else {
      argv[write++] = argv[i];
    }
  }
  argc = write;
  if (!options.scenario.empty()) {
    if (std::find(scenario_names.begin(), scenario_names.end(),
                  options.scenario) == scenario_names.end() &&
        options.scenario != "long_park_patrol" &&
        options.scenario != "reboot_while_driving") {
      throw std::invalid_argument("unknown --scenario: " + options.scenario);
    }
    scenario_names = {options.scenario};
  }
  if (options.suite != "drift" && options.suite != "ekf") {
    throw std::invalid_argument("unknown --suite: " + options.suite);
  }
  if (options.backend != "slam" && options.backend != "mapping" &&
      options.backend != "amcl" && options.backend != "none") {
    throw std::invalid_argument("unknown --backend: " + options.backend);
  }
}
} // namespace
int main(int argc, char **argv) {
  sim::die_with_parent();
  try {
    parse_options(argc, argv);
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    return 2;
  }
  testing::InitGoogleTest(&argc, argv);
  if (testing::GTEST_FLAG(filter) == "*") {
    testing::GTEST_FLAG(filter) =
        options.suite == "ekf" ? "EkfGroundTruth.*" : "Localization/*";
  }
  const bool list_only = testing::GTEST_FLAG(list_tests);
  if (list_only) {
    return RUN_ALL_TESTS();
  }
  if (options.gui) {
    const auto error = sim::display_error();
    if (!error.empty()) {
      options.gui = false;
      std::cout << error
                << ": no gz or rviz2 windows. Watch in Foxglove on port 8765 "
                   "(foxglove.launch.py)."
                << std::endl;
    }
  }
  rclcpp::init(argc, argv);
  const auto start = Clock::now();
  int result = 1;
  {
    timing::Suite suite(options.suite == "ekf" ? "test_ekf_ground_truth"
                                               : "test_localization_drift");
    sim::check_no_orphans("pre-flight");
    result = RUN_ALL_TESTS();
    stop_sim();
    sim::check_no_orphans("post-flight (should be empty if teardown worked)");
  }
  std::cout << "============================= suite timing "
               "============================="
            << std::endl;
  for (const auto &line : timing::report()) {
    std::cout << line << std::endl;
  }
  const auto *unit = testing::UnitTest::GetInstance();
  std::cout << "=== " << unit->successful_test_count() << " passed";
  if (unit->failed_test_count()) {
    std::cout << ", " << unit->failed_test_count() << " failed";
  }
  if (unit->skipped_test_count()) {
    std::cout << ", " << unit->skipped_test_count() << " skipped";
  }
  std::cout << " in "
            << fixed(
                   std::chrono::duration<double>(Clock::now() - start).count(),
                   2)
            << "s ===" << std::endl;
  timing::set_sim_clock({});
  rclcpp::shutdown();
  return result;
}
