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

// Ghost routes and combat inputs; our robot's drive belongs to firmware.
// see README.md for design rationale

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "gz/msgs/boolean.pb.h"
#include "gz/msgs/double.pb.h"
#include "gz/msgs/empty.pb.h"
#include "gz/msgs/pose.pb.h"
#include "gz/msgs/pose_v.pb.h"
#include "gz/msgs/scene.pb.h"
#include "gz/msgs/visual.pb.h"
#include "gz/transport/Node.hh"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sim/combat.hpp"
#include "sim/cv_head_aim_core.hpp"
#include "sim/field.hpp"
#include "sim/keyed_noise.hpp"
#include "sim/match_scenario.hpp"
#include "std_msgs/msg/header.hpp"
#include "urdf/model.h"

namespace {
using Vector2 = Eigen::Vector2d;
using Vector3 = Eigen::Vector3d;
using Matrix4 = Eigen::Matrix4d;
using Route = std::vector<Vector2>;

struct PipeCloser {
  void operator()(FILE *file) const { pclose(file); }
};

builtin_interfaces::msg::Time message_time(const rclcpp::Time &time) {
  return rclcpp::convert_rcl_time_to_sec_nanos(time.nanoseconds());
}

const std::map<std::string, Route> kRoutes = [] {
  std::map<std::string, Route> result;
  for (const auto &[name, points] : sim::match_scenario::routes()) {
    for (const auto &point : points) {
      result[name].emplace_back(point[0], point[1]);
    }
  }
  return result;
}();
const std::vector<std::string> kRouteNames = {"sentry", "opponent_0", "ally_0",
                                              "opponent_1"};
const auto &kTeams = sim::match_scenario::teams();
using sim::match_scenario::match_duration;
struct RobotSample {
  Vector2 position, velocity;
  double yaw, spin;
};
RobotSample sample_robot(const std::string &name, double seconds,
                         const std::string &stage) {
  const auto sample = sim::match_scenario::sample_robot(name, seconds, stage);
  return {{sample.position[0], sample.position[1]},
          {sample.velocity[0], sample.velocity[1]},
          sample.yaw,
          sample.spin};
}

Matrix4 pose_matrix(const gz::msgs::Pose &pose) {
  const auto &p = pose.position();
  const auto &q = pose.orientation();
  return sim::combat::pose_matrix(
      Vector3(p.x(), p.y(), p.z()),
      Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z()));
}

// CPython Random's integer seeding, 53-bit random(), and cached Box-Muller
// gauss().
class PythonRandom {
public:
  explicit PythonRandom(int64_t seed) {
    uint64_t magnitude = seed < 0 ? static_cast<uint64_t>(-(seed + 1)) + 1 : static_cast<uint64_t>(seed);
    std::vector<uint32_t> key;
    do {
      key.push_back(static_cast<uint32_t>(magnitude));
      magnitude >>= 32;
    } while (magnitude);
    init_by_array(key);
  }

  double gauss(double sigma) {
    double z;
    if (next_gauss_) {
      z = *next_gauss_;
      next_gauss_.reset();
    } else {
      const double angle = random() * (2.0 * M_PI);
      const double radius = std::sqrt(-2.0 * std::log(1.0 - random()));
      z = std::cos(angle) * radius;
      next_gauss_ = std::sin(angle) * radius;
    }
    return z * sigma;
  }

private:
  static constexpr size_t kN = 624;
  static constexpr size_t kM = 397;

  void init_by_array(const std::vector<uint32_t> &key) {
    state_[0] = 19650218u;
    for (size_t i = 1; i < kN; ++i) {
      state_[i] = 1812433253u * (state_[i - 1] ^ (state_[i - 1] >> 30)) + i;
    }
    size_t i = 1, j = 0;
    for (size_t k = std::max(kN, key.size()); k > 0; --k) {
      state_[i] =
          (state_[i] ^ ((state_[i - 1] ^ (state_[i - 1] >> 30)) * 1664525u)) +
          key[j] + j;
      if (++i >= kN) {
        state_[0] = state_[kN - 1];
        i = 1;
      }
      if (++j >= key.size()) {
        j = 0;
      }
    }
    for (size_t k = kN - 1; k > 0; --k) {
      state_[i] = (state_[i] ^
                   ((state_[i - 1] ^ (state_[i - 1] >> 30)) * 1566083941u)) -
                  i;
      if (++i >= kN) {
        state_[0] = state_[kN - 1];
        i = 1;
      }
    }
    state_[0] = 0x80000000u;
    index_ = kN;
  }

  uint32_t next_uint32() {
    if (index_ >= kN) {
      for (size_t i = 0; i < kN; ++i) {
        const uint32_t y =
            (state_[i] & 0x80000000u) | (state_[(i + 1) % kN] & 0x7fffffffu);
        state_[i] =
            state_[(i + kM) % kN] ^ (y >> 1) ^ ((y & 1u) ? 0x9908b0dfu : 0u);
      }
      index_ = 0;
    }
    uint32_t y = state_[index_++];
    y ^= y >> 11;
    y ^= (y << 7) & 0x9d2c5680u;
    y ^= (y << 15) & 0xefc60000u;
    y ^= y >> 18;
    return y;
  }

  double random() {
    const uint32_t a = next_uint32() >> 5;
    const uint32_t b = next_uint32() >> 6;
    return (a * 67108864.0 + b) / 9007199254740992.0;
  }

  std::array<uint32_t, kN> state_{};
  size_t index_ = kN;
  std::optional<double> next_gauss_;
};

std::vector<Matrix4> armor_offsets() {
  const std::string path = ament_index_cpp::get_package_share_directory("sim") +
                           "/urdf/sentry_v2.urdf.xacro";
  const std::string command = "xacro '" + path + "'";
  std::unique_ptr<FILE, PipeCloser> pipe(popen(command.c_str(), "r"));
  if (!pipe) {
    throw std::runtime_error("could not run xacro for armor offsets");
  }
  std::string xml;
  std::array<char, 4096> buffer{};
  while (const size_t count =
             fread(buffer.data(), 1, buffer.size(), pipe.get())) {
    xml.append(buffer.data(), count);
  }
  urdf::Model model;
  if (!model.initString(xml)) {
    throw std::runtime_error("could not parse expanded sentry URDF");
  }
  std::vector<Matrix4> offsets;
  for (int i = 0; i < 4; ++i) {
    const auto link = model.getLink("armor_" + std::to_string(i));
    if (!link || !link->parent_joint) {
      throw std::runtime_error("sentry URDF is missing an armor joint");
    }
    const auto &origin = link->parent_joint->parent_to_joint_origin_transform;
    offsets.push_back(sim::combat::pose_matrix(
        Vector3(origin.position.x, origin.position.y, origin.position.z),
        Eigen::Quaterniond(origin.rotation.w, origin.rotation.x,
                           origin.rotation.y, origin.rotation.z)));
  }
  return offsets;
}
} // namespace

class MatchEnvironment : public rclcpp::Node {
public:
  MatchEnvironment()
      : Node("match_environment"),
        seed_(static_cast<uint64_t>(declare_parameter("seed", 2026))) {
    declare_parameter("active", false);
    declare_parameter("start_time_s", -1.0);
    stage_ = declare_parameter("stage", std::string("mcb_drive"));
    // Shifts the red robots' scripted routes and spin-up later, so test runs can vary
    // the encounter with the sentry's own (navigated) drive.
    red_delay_s_ = declare_parameter("red_delay_s", 0.0);
    for (const auto &name : kRouteNames) {
      hp_[name] = 400;
    }
    position_ = kRoutes.at("sentry").front();
    path_names_ =
        stage_ == "mcb_match"
            ? std::vector<std::string>{"opponent_0", "opponent_1", "ally_0"}
            : std::vector<std::string>{"opponent_0"};
    for (const auto &name : path_names_) {
      path_pubs_[name] = create_publisher<nav_msgs::msg::Odometry>(
          "/sim/match/" + name + "/path", 10);
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/sim/raw_odom", 10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          on_odom(*message);
        });
    if (stage_ == "mcb_match") {
      setup_combat();
    }
    param_callback_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params) {
          return on_params(params);
        });
    deterministic_ = declare_parameter("deterministic_epoch_zero", false);
    if (deterministic_) {
      if (!get_parameter("use_sim_time").as_bool()) {
        throw std::invalid_argument("deterministic_epoch_zero requires use_sim_time");
      }
      ready_pub_ = create_publisher<std_msgs::msg::Header>(
          "~/ready", rclcpp::QoS(1).reliable().transient_local());
      // While the clock stands still, send the latest paths again: a sample the gz side
      // missed would stall the simulation (the mover keys them by stamp).
      // Truth arrives on gz's threads and wakes nothing here: poll for it.
      drain_timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {drain_ticks();});
      resend_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
        const int64_t clock = now().nanoseconds();
        if (clock == last_wall_clock_ns_) {
          for (const auto & [name, message] : last_paths_) {path_pubs_.at(name)->publish(message);}
        }
        last_wall_clock_ns_ = clock;
      });
      clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
          "/clock", rclcpp::ClockQoS(), [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
            if (timer_ || epoch_failed_) return;
            if (msg->clock.sec != 0 || msg->clock.nanosec != 0 || now().nanoseconds() != 0) {
              epoch_failed_ = true;
              RCLCPP_ERROR(get_logger(), "match environment missed epoch zero");
              return;
            }
            timer_ = create_timer(std::chrono::duration<double>(0.01), [this] { tick(); });
            if (now().nanoseconds() != 0) {
              timer_->cancel();
              epoch_failed_ = true;
              return;
            }
            ready_pub_->publish(std_msgs::msg::Header{});
          });
    } else {
      timer_ = create_timer(std::chrono::duration<double>(0.01), [this] { tick(); });
    }
    RCLCPP_INFO(get_logger(), "spawn-to-center scenario: %.2f sim seconds",
                match_duration(stage_));
  }

private:
  struct Truth {
    double stamp_s;
    Matrix4 root;
  };

  rcl_interfaces::msg::SetParametersResult
  on_params(const std::vector<rclcpp::Parameter> &params) {
    for (const auto &param : params) {
      if (param.get_name() == "active") {
        if (deterministic_) {
          // The next tick's time, not whenever this callback ran.
          start_s_ = std::nullopt;
          start_pending_ = param.as_bool();
          start_after_s_ = get_parameter("start_time_s").as_double();
        } else {
          start_s_ = param.as_bool() ? std::optional<double>(now().seconds())
                                     : std::nullopt;
        }
      }
    }
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
  }

  void on_odom(const nav_msgs::msg::Odometry &message) {
    const auto &p = message.pose.pose.position;
    const auto &q = message.pose.pose.orientation;
    const auto &v = message.twist.twist.linear;
    position_ = Vector2(p.x, p.y);
    const double tx = 2.0 * (q.y * v.z - q.z * v.y);
    const double ty = 2.0 * (q.z * v.x - q.x * v.z);
    const double tz = 2.0 * (q.x * v.y - q.y * v.x);
    world_velocity_ = Vector2(v.x + q.w * tx + q.y * tz - q.z * ty,
                              v.y + q.w * ty + q.z * tx - q.x * tz);
    odom_hist_.push_back({rclcpp::Time(message.header.stamp).seconds(), position_, world_velocity_});
    while (odom_hist_.size() > 64) {odom_hist_.pop_front();}
    if (deterministic_) {drain_ticks();}
  }

  nav_msgs::msg::Odometry
  path_message(const std::string &name, const Vector2 &position,
               const Vector2 &velocity, double yaw, double spin,
               const builtin_interfaces::msg::Time &stamp) const {
    nav_msgs::msg::Odometry message;
    message.header.stamp = stamp;
    message.header.frame_id = "map";
    message.child_frame_id = name;
    message.pose.pose.position.x = position.x();
    message.pose.pose.position.y = position.y();
    message.pose.pose.orientation.z = std::sin(yaw / 2.0);
    message.pose.pose.orientation.w = std::cos(yaw / 2.0);
    const double c = std::cos(yaw), s = std::sin(yaw);
    message.twist.twist.linear.x = c * velocity.x() + s * velocity.y();
    message.twist.twist.linear.y = -s * velocity.x() + c * velocity.y();
    message.twist.twist.angular.z = spin;
    return message;
  }

  struct Snapshot
  {
    std::map<std::string, Truth> truth;
    std::vector<std::string> order;
    Vector2 sentry_position = Vector2::Zero(), sentry_velocity = Vector2::Zero();
  };

  void tick() {
    if (!deterministic_) {
      run(now(), nullptr);
      return;
    }
    // Lockstep: the tick's own time, not a later clock this callback happens to see.
    pending_.emplace_back(++ticks_ * 10000000LL, get_clock()->get_clock_type());
    drain_ticks();
  }

  // A tick uses the gz truth and the sentry's odometry as of fixed offsets before it, once
  // they have arrived, not whatever the latest message was when the callback ran.
  bool snapshot_for(const rclcpp::Time &tick, Snapshot &out) {
    if (stage_ != "mcb_match") {
      return true;
    }
    const double at = tick.seconds();
    constexpr double kTruthLag = 0.008, kOdomLag = 0.025;
    std::lock_guard<std::mutex> lock(truth_mutex_);
    for (const auto &name : kRouteNames) {
      const auto found = truth_hist_.find(name);
      if (found == truth_hist_.end() || found->second.empty() ||
          found->second.back().stamp_s < at - kTruthLag) {
        return false;
      }
      const Truth *chosen = nullptr;
      for (const auto &sample : found->second) {
        if (sample.stamp_s <= at - kTruthLag) {chosen = &sample;}
      }
      if (chosen) {
        out.truth[name] = *chosen;
        out.order.push_back(name);
      }
    }
    if (odom_hist_.empty() || odom_hist_.back().stamp_s < at - kOdomLag) {
      return false;
    }
    for (const auto &sample : odom_hist_) {
      if (sample.stamp_s <= at - kOdomLag) {
        out.sentry_position = sample.position;
        out.sentry_velocity = sample.velocity;
      }
    }
    return true;
  }

  void drain_ticks() {
    while (!pending_.empty()) {
      Snapshot snapshot;
      if (!snapshot_for(pending_.front(), snapshot)) {
        const auto wall = std::chrono::steady_clock::now();
        if (!waiting_) {
          waiting_ = true;
          wait_since_ = wall;
        }
        if (wall - wait_since_ < std::chrono::seconds(5)) {
          return;
        }
        RCLCPP_ERROR(get_logger(), "match environment: inputs for tick %.3f s never arrived",
                     pending_.front().seconds());
      }
      waiting_ = false;
      run(pending_.front(), &snapshot);
      pending_.pop_front();
    }
  }

  void run(const rclcpp::Time &current, const Snapshot *snapshot) {
    // The first tick after the harness tick the activation was made at, not after whichever
    // of this node's callbacks happened to run first.
    if (start_pending_ && current.seconds() > start_after_s_) {
      start_s_ = current.seconds();
      start_pending_ = false;
    }
    const double seconds = current.seconds();
    const double elapsed = start_s_ ? std::max(seconds - *start_s_, 0.0) : 0.0;

    std::map<std::string, Truth> truth;
    std::vector<std::string> order;
    if (snapshot) {
      truth = snapshot->truth;
      order = snapshot->order;
    } else {
      std::lock_guard<std::mutex> lock(truth_mutex_);
      truth = truth_;
      order = truth_order_;
    }
    std::map<std::string, std::pair<Vector2, Vector2>> samples;
    samples["sentry"] = snapshot ? std::make_pair(snapshot->sentry_position, snapshot->sentry_velocity)
                                 : std::make_pair(position_, world_velocity_);
    std::map<std::string, nav_msgs::msg::Odometry> messages;
    for (const auto &name : path_names_) {
      auto robot = sample_robot(
          name, kTeams.at(name) == "red" ? elapsed - red_delay_s_ : elapsed, stage_);
      if (hp_.at(name) == 0) {
        const auto found = truth.find(name);
        if (found != truth.end()) {
          const auto &pose = stopped_roots_.try_emplace(name, found->second.root).first->second;
          robot.position = pose.topRightCorner<2, 1>();
          robot.yaw = std::atan2(pose(1, 0), pose(0, 0));
        }
        robot.velocity.setZero();
        robot.spin = 0.0;
      }
      samples[name] = {robot.position, robot.velocity};
      messages[name] = path_message(name, robot.position, robot.velocity, robot.yaw,
                                    robot.spin, message_time(current));
    }
    if (stage_ == "mcb_match" && start_s_ && elapsed < match_duration(stage_)) {
      combat(current, samples, truth, order);
    }
    for (auto &[name, message] : messages) {
      if (deterministic_) {
        // The mover turns the head to these (no gz joint command to race the physics step).
        const auto head = head_targets_.find(name);
        if (head != head_targets_.end()) {
          message.twist.twist.angular.x = head->second[0];
          message.twist.twist.angular.y = head->second[1];
        }
      }
      last_paths_[name] = message;
      path_pubs_.at(name)->publish(message);
    }
  }

  void setup_combat() {
    darken_defeated_armor_ = declare_parameter("darken_defeated_armor", true);
    gz_ = std::make_unique<gz::transport::Node>();
    armor_offsets_ = armor_offsets();
    for (const auto &name : path_names_) {
      head_commands_[name] = {
          gz_->Advertise<gz::msgs::Double>("/model/" + name +
                                           "/joint/headlink/cmd_pos"),
          gz_->Advertise<gz::msgs::Double>("/model/" + name +
                                           "/joint/headpitch/cmd_pos")};
      shot_pubs_[name] = create_publisher<std_msgs::msg::Header>(
          "/sim/match/" + name + "/shot", 10);
    }
    for (const auto &name : kRouteNames) {
      gz_->Subscribe<gz::msgs::Pose_V>(
          "/model/" + name + "/pose",
          [this, name](const gz::msgs::Pose_V &message) {
            on_truth(name, message);
          });
    }
    referee_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/sim/match/referee", 10,
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
          on_referee(*message);
        });
  }

  void on_referee(const diagnostic_msgs::msg::DiagnosticArray &message) {
    for (const auto &status : message.status) {
      for (const auto &value : status.values) {
        if (value.key == "hp" && hp_.count(status.name)) {
          hp_.at(status.name) = std::stoi(value.value);
          if (darken_defeated_armor_ && hp_.at(status.name) == 0 &&
              !dark_armor_.count(status.name) &&
              darken_armor(status.name)) {
            dark_armor_.insert(status.name);
            RCLCPP_INFO(get_logger(), "Darkened armor on defeated robot %s", status.name.c_str());
          }
        }
        if (value.key == "center_ready") center_ready_ = value.value == "true";
      }
    }
  }

  bool darken_armor(const std::string &name) {
    gz::msgs::Scene scene;
    bool result = false;
    if (!gz_->Request(sim::field::world_path("scene/info"), gz::msgs::Empty{}, 250u,
                      scene, result) || !result) {
      return false;
    }
    size_t darkened = 0, lights = 0;
    for (const auto &model : scene.model()) {
      if (model.name() != name) continue;
      for (const auto &link : model.link()) {
        for (const auto &visual : link.visual()) {
          // URDF reduction can place the armor and its light strips on root.
          if (link.name().rfind("armor_", 0) != 0 &&
              visual.name().find("armor_") == std::string::npos &&
              link.name().rfind("light_strip_", 0) != 0 &&
              visual.name().find("light_strip_") == std::string::npos) continue;
          ++lights;
          gz::msgs::Visual command;
          command.set_id(visual.id());
          auto *material = command.mutable_material();
          for (auto *color : {material->mutable_ambient(), material->mutable_diffuse()}) {
            color->set_r(.07);
            color->set_g(.07);
            color->set_b(.07);
            color->set_a(1.);
          }
          material->mutable_emissive()->set_a(1.);
          gz::msgs::Boolean reply;
          if (gz_->Request(sim::field::world_path("visual_config"), command, 250u,
                           reply, result) && result && reply.data()) {
            ++darkened;
          }
        }
      }
    }
    return lights >= armor_offsets_.size() && darkened == lights;
  }

  void on_truth(const std::string &name, const gz::msgs::Pose_V &message) {
    const gz::msgs::Pose *model = nullptr;
    const gz::msgs::Pose *root = nullptr;
    for (const auto &pose : message.pose()) {
      if (pose.name() == name) {
        model = &pose;
      }
      if (pose.name() == name + "::root") {
        root = &pose;
      }
    }
    if (!model || !root) {
      return;
    }
    const double stamp_s =
        model->header().stamp().sec() + model->header().stamp().nsec() * 1e-9;
    const Truth sample{stamp_s, pose_matrix(*model) * pose_matrix(*root)};
    std::lock_guard<std::mutex> lock(truth_mutex_);
    if (!truth_.count(name)) {
      truth_order_.push_back(name);
    }
    truth_[name] = sample;
    auto & history = truth_hist_[name];
    history.push_back(sample);
    while (history.size() > 256) {history.pop_front();}
  }

  void
  combat(const rclcpp::Time &current,
         const std::map<std::string, std::pair<Vector2, Vector2>> &samples,
         const std::map<std::string, Truth> &truth,
         const std::vector<std::string> &order) {
    const double seconds = current.seconds();
    for (const auto &name : path_names_) {
      if (hp_.at(name) == 0 || !truth.count(name) ||
          seconds - truth.at(name).stamp_s > 0.1) {
        continue;
      }
      const Matrix4 &root = truth.at(name).root;
      std::optional<std::string> target;
      double nearest = 0.0;
      for (const auto &enemy : order) {
        if (kTeams.at(enemy) == kTeams.at(name) || hp_.at(enemy) <= 0 ||
            seconds - truth.at(enemy).stamp_s > 0.1) {
          continue;
        }
        const double distance = (truth.at(enemy).root.topRightCorner<2, 1>() -
                                 root.topRightCorner<2, 1>())
                                    .norm();
        if (!target || distance < nearest) {
          target = enemy;
          nearest = distance;
        }
      }
      if (!target) {
        continue;
      }
      const Matrix4 &target_root = truth.at(*target).root;
      Matrix4 panel = Matrix4::Zero();
      double facing = 0.0;
      bool first = true;
      for (const auto &offset : armor_offsets_) {
        const Matrix4 candidate = target_root * offset;
        const double score = candidate.topLeftCorner<3, 1>().dot(
            root.topRightCorner<3, 1>() - candidate.topRightCorner<3, 1>());
        if (first || score > facing) {
          panel = candidate;
          facing = score;
          first = false;
        }
      }
      Vector3 aim = panel.topRightCorner<3, 1>();
      const double flight = (aim - root.topRightCorner<3, 1>()).norm() / sim::combat::kMuzzleSpeed;
      aim.head<2>() += samples.at(*target).second * flight;
      aim.z() += 9.80665 * flight * flight / 2.0;
      const Vector3 relative =
          (root.inverse() * Eigen::Vector4d(aim.x(), aim.y(), aim.z(), 1.0))
              .head<3>();
      auto [yaw, pitch] = sim::cv_head_aim::solve_head_angles(relative);
      // Keyed by the shooter's truth sample, not drawn from one shared stream.
      PythonRandom noise(aim_noise_key(name, truth.at(name).stamp_s));
      yaw += noise.gauss(0.015);
      pitch += noise.gauss(0.015);
      if (deterministic_) {
        head_targets_[name] = {yaw, std::clamp(pitch, -0.6, 0.6)};
      } else {
        gz::msgs::Double yaw_message;
        yaw_message.set_data(yaw);
        head_commands_.at(name)[0].Publish(yaw_message);
        gz::msgs::Double pitch_message;
        pitch_message.set_data(std::clamp(pitch, -0.6, 0.6));
        head_commands_.at(name)[1].Publish(pitch_message);
      }
      if (!center_ready_) {
        continue;
      }
      if (seconds >= next_fire_[name]) {
        std_msgs::msg::Header shot;
        shot.stamp = message_time(current);
        shot.frame_id = name + "/muzzle";
        shot_pubs_.at(name)->publish(shot);
        next_fire_[name] = seconds + 0.5;
      }
    }
  }

  // PythonRandom takes a non-negative 62-bit seed.
  int64_t aim_noise_key(const std::string &name, double stamp_s) const {
    const auto robot = static_cast<uint64_t>(
        std::distance(path_names_.begin(), std::find(path_names_.begin(), path_names_.end(), name)));
    return static_cast<int64_t>(
        sim::noise_key(seed_, robot, std::llround(stamp_s * 1e9)) >> 2);
  }

  std::string stage_;
  double red_delay_s_ = 0.0;
  uint64_t seed_;
  std::map<std::string, int> hp_;
  std::map<std::string, Matrix4> stopped_roots_;
  bool darken_defeated_armor_ = true;
  std::set<std::string> dark_armor_;
  Vector2 world_velocity_ = Vector2::Zero();
  std::map<std::string, Truth> truth_;
  std::vector<std::string> truth_order_;
  std::mutex truth_mutex_;
  std::map<std::string, double> next_fire_;
  std::optional<double> start_s_;
  bool deterministic_ = false, start_pending_ = false;
  double start_after_s_ = -1.0;
  std::map<std::string, nav_msgs::msg::Odometry> last_paths_;
  struct OdomSample
  {
    double stamp_s;
    Vector2 position, velocity;
  };
  std::deque<OdomSample> odom_hist_;
  std::map<std::string, std::deque<Truth>> truth_hist_;
  std::deque<rclcpp::Time> pending_;
  bool waiting_ = false;
  std::chrono::steady_clock::time_point wait_since_;
  std::map<std::string, std::array<double, 2>> head_targets_;
  int64_t last_wall_clock_ns_ = -1;
  rclcpp::TimerBase::SharedPtr resend_timer_, drain_timer_;
  int64_t ticks_ = 0;
  Vector2 position_ = Vector2::Zero();
  bool center_ready_ = false;
  std::vector<std::string> path_names_;
  std::map<std::string, rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr>
      path_pubs_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      referee_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      param_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool epoch_failed_ = false;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr ready_pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  std::unique_ptr<gz::transport::Node> gz_;
  std::vector<Matrix4> armor_offsets_;
  std::map<std::string, std::array<gz::transport::Node::Publisher, 2>>
      head_commands_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr>
      shot_pubs_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MatchEnvironment>());
  rclcpp::shutdown();
  return 0;
}
