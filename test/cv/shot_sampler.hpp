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

#ifndef SIM__TEST__CV__SHOT_SAMPLER_HPP_
#define SIM__TEST__CV__SHOT_SAMPLER_HPP_

#include <algorithm>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "AimPlannerConstants.hpp"
#include "LauncherHeat.hpp"
#include "sim/aim_progress.hpp"
#include "sim/cv_bench.hpp"
#include "sim/mcb_aim_topics.hpp"
#include "sim/referee_launcher.hpp"
#include "sim/suite_node.hpp"

namespace cb = sim::cv_bench;
using sim::RefereeLauncher;

// Everything one cell accumulates. ShotSampler::reset() replaces it whole, so a field
// added here can't carry over into the next cell.
struct ShotState {
  struct Fire {
    double exit;
    int delay;
  };
  struct Shot {
    Fire fire;
    double impact, range, speed;
    cb::Vec origin, dir;
  };
  struct Mark {
    double t;
    bool hit;
    cb::Vec origin, endpoint;
  };
  std::deque<cb::Truth> truth, shooter;
  std::deque<std::pair<double, cb::Vec>> aims;
  std::vector<cb::Json> records;
  std::vector<double> misses;
  int fired = 0, hits = 0, launcher_violations = 0;
  double aim_yaw_tv = 0, aim_pitch_tv = 0;
  int panel_flips = 0, scored_aims = 0;
  double stagger = 0;
  std::vector<uint32_t> crossings;
  // Target and shooter truth samples missing since the window opened.
  int lost_truth = 0;
  int64_t cell_start_ns_ = 0, start_ns_ = 0, stop_ns_ = 0;
  std::optional<uint32_t> last_request_ms_;
  RefereeLauncher launcher_;
  bool gating_ = false;
  double last_crossing_sample_ = -1;
  std::optional<std::pair<double, double>> crossing_phase_;
  std::optional<std::pair<double, double>> last_aim_angles_;
  std::optional<int> last_selected_panel_;
  std::vector<Fire> unlaunched_;
  std::vector<Shot> pending_;
  std::vector<Mark> marks_;
};

// One node scores the whole suite, so its topics never leave the graph between cells.
class ShotSampler : public sim::SimTimeNode, public ShotState {
public:
  ShotSampler() : SimTimeNode("shot_hit_test_sampler") {
    truth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/target/ground_truth_odom", 10,
        [this](const nav_msgs::msg::Odometry &m) {
          const int64_t ns = rclcpp::Time(m.header.stamp).nanoseconds();
          if (ns < cell_start_ns_)
            return report(aim_progress_.on_truth(ns));
          const auto &p = m.pose.pose.position;
          double t = stamp_s(m.header.stamp),
                 y = 2 * std::atan2(m.pose.pose.orientation.z,
                                    m.pose.pose.orientation.w);
          if (!truth.empty())
            y = truth.back().yaw + std::atan2(std::sin(y - truth.back().yaw),
                                              std::cos(y - truth.back().yaw));
          const auto &q = m.pose.pose.orientation;
          const auto &v = m.twist.twist.linear;
          count_lost(truth, t);
          truth.push_back({t, {p.x, p.y, p.z},
              Eigen::Quaterniond(q.w, q.x, q.y, q.z) * cb::Vec{v.x, v.y, v.z},
              y, m.twist.twist.angular.z});
          while (t - truth.front().t > 1)
            truth.pop_front();
          measure_crossings();
          launch_due(t);
          resolve(t);
          report(aim_progress_.on_truth(ns));
        });
    shooter_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/shooter/ground_truth_odom", 10,
        [this](const nav_msgs::msg::Odometry &m) {
          const int64_t ns = rclcpp::Time(m.header.stamp).nanoseconds();
          if (ns < cell_start_ns_)
            return report(aim_progress_.on_shooter(ns));
          const auto &p = m.pose.pose.position;
          const auto &q = m.pose.pose.orientation;
          const auto &v = m.twist.twist.linear;
          double t = stamp_s(m.header.stamp);
          count_lost(shooter, t);
          shooter.push_back(
              {t,
               {p.x, p.y, p.z},
               Eigen::Quaterniond(q.w, q.x, q.y, q.z) * cb::Vec{v.x, v.y, v.z},
               0,
               0});
          while (t - shooter.front().t > 1)
            shooter.pop_front();
          measure_crossings();
          report(aim_progress_.on_shooter(ns));
        });
    // An indexer request: shot_hit's exit is the request plus the firmware's
    // request-to-exit latency (x); y is plan time to exit, for the log.
    fire_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
        sim::mcb_aim::kFireTopic, rclcpp::QoS(100),
        [this](const geometry_msgs::msg::Vector3Stamped &m) {
          const auto ns = rclcpp::Time(m.header.stamp).nanoseconds();
          if (!in_window(ns))
            return;
          const auto ms = static_cast<uint32_t>(ns / 1'000'000);
          if (last_request_ms_ && ms - *last_request_ms_ < subsystems::kSentryShotIntervalMs)
            ++launcher_violations;
          last_request_ms_ = ms;
          ++fired;
          unlaunched_.push_back({stamp_s(m.header.stamp) + m.vector.x,
                                 static_cast<int>(std::lround(m.vector.y * 1000))});
        });
    cv_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        sim::mcb_aim::kAimTopic, rclcpp::QoS(100),
        [this](const geometry_msgs::msg::PointStamped &m) {
          const int64_t ns = rclcpp::Time(m.header.stamp).nanoseconds();
          if (ns < cell_start_ns_)
            return report(aim_progress_.on_aim(ns));
          double t = stamp_s(m.header.stamp);
          aims.push_back({t, {m.point.x, m.point.y, m.point.z}});
          while (t - aims.front().first > 1)
            aims.pop_front();
          if (in_window(ns) &&
              !shooter.empty() && !truth.empty()) {
            const cb::Vec delta = cb::Vec{m.point.x, m.point.y, m.point.z} - shooter.back().center;
            const double horizontal = std::hypot(delta.x(), delta.y());
            const double yaw = std::atan2(delta.y(), delta.x());
            const double pitch = std::atan2(delta.z(), horizontal);
            if (last_aim_angles_) {
              aim_yaw_tv += std::abs(std::atan2(std::sin(yaw - last_aim_angles_->first),
                                                std::cos(yaw - last_aim_angles_->first)));
              aim_pitch_tv += std::abs(std::atan2(std::sin(pitch - last_aim_angles_->second),
                                                  std::cos(pitch - last_aim_angles_->second)));
            }
            last_aim_angles_ = std::pair{yaw, pitch};
            const double arrival = t + delta.norm() / cb::kMuzzleSpeed;
            auto predicted = cb::interpolate(truth, arrival);
            predicted.center += predicted.velocity * (arrival - predicted.t);
            predicted.yaw += predicted.yaw_rate * (arrival - predicted.t);
            const auto panels = cb::panel_poses(predicted.center,
                                                cb::rpy(0, 0, predicted.yaw), stagger);
            int selected = 0;
            double nearest = std::numeric_limits<double>::infinity();
            for (int k = 0; k < 4; ++k) {
              const double distance = (panels[k].pos - cb::Vec{m.point.x, m.point.y, m.point.z}).squaredNorm();
              if (distance < nearest) { nearest = distance; selected = k; }
            }
            if (last_selected_panel_ && selected != *last_selected_panel_)
              ++panel_flips;
            last_selected_panel_ = selected;
            ++scored_aims;
          }
          report(aim_progress_.on_aim(ns));
        });
    progress_ = create_publisher<std_msgs::msg::Header>("/bench/progress", 10);
    // Reliable: a held clock sends no later tick to make up for a lost one.
    tick_sub_ = create_subscription<std_msgs::msg::Header>(
        "/cv/target/tick", rclcpp::QoS(100),
        [this](const std_msgs::msg::Header &m) {
          // The stand-in names a frame only on a tick that sent an aim.
          report(aim_progress_.on_tick(rclcpp::Time(m.stamp).nanoseconds(),
                                       !m.frame_id.empty()));
        });
    markers_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/shot_markers", 10);
    marker_timer_ = create_wall_timer(std::chrono::duration<double>(1. / 30),
                                      [this]() { publish_markers(); });
    ready_pub_ = create_publisher<std_msgs::msg::Header>(
        "/bench/ready", rclcpp::QoS(1).reliable().transient_local());
    ready_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {
      if (truth_sub_->get_publisher_count() &&
          shooter_sub_->get_publisher_count() &&
          fire_sub_->get_publisher_count() &&
          cv_sub_->get_publisher_count() &&
          tick_sub_->get_publisher_count() &&
          progress_->get_subscription_count()) {
        ready_pub_->publish(std_msgs::msg::Header{});
        ready_timer_->cancel();
      }
    });
  }
  // Tell sim_clock which tick this scorer has handled.
  void report(std::optional<int64_t> tick_ns) {
    if (!tick_ns)
      return;
    std_msgs::msg::Header done;
    done.stamp = rclcpp::Time(*tick_ns);
    handled_s_ = stamp_s(done.stamp);
    progress_->publish(done);
  }
  // Start a cell from nothing. Messages stamped before now still count as progress but
  // are not scored.
  void reset(double cell_stagger) {
    ShotState fresh;
    fresh.stagger = cell_stagger;
    fresh.cell_start_ns_ = get_clock()->now().nanoseconds();
    static_cast<ShotState &>(*this) = std::move(fresh);
  }
  void score_window(uint32_t start_ms, uint32_t stop_ms, bool gating) {
    start_ns_ = int64_t{start_ms} * 1'000'000;
    stop_ns_ = int64_t{stop_ms} * 1'000'000;
    gating_ = gating;
    aim_yaw_tv = aim_pitch_tv = 0;
    panel_flips = scored_aims = 0;
    last_aim_angles_.reset();
    last_selected_panel_.reset();
    records.clear();
    misses.clear();
    pending_.clear();
    unlaunched_.clear();
  }
  bool in_window(int64_t ns) const {
    return ns >= start_ns_ && ns < stop_ns_;
  }
  // target_driver samples at 60 Hz; the paced clock stretches that to 20 ms at most.
  void count_lost(const std::deque<cb::Truth> &history, double t) {
    constexpr double kPeriodS = 1. / 60;
    if (start_ns_ && t * 1e9 >= start_ns_ && !history.empty() &&
        t - history.back().t > 1.5 * kPeriodS)
      lost_truth += static_cast<int>(std::lround((t - history.back().t) / kPeriodS)) - 1;
  }
  void measure_crossings() {
    if (!gating_ || shooter.empty())
      return;
    for (const auto &p : truth) {
      if (p.t <= last_crossing_sample_)
        continue;
      if (p.t > shooter.back().t)
        break;
      last_crossing_sample_ = p.t;
      const cb::Vec delta = cb::interpolate(shooter, p.t).center - p.center;
      const double phase = p.yaw - std::atan2(delta.y(), delta.x());
      const double distance = std::max(0., delta.norm() - cb::kPanelRadiusX);
      const double request = p.t - aim::AimTuning{}.firmware_latency_s -
                             distance / cb::kMuzzleSpeed;
      if (crossing_phase_) {
        const auto [previous, previous_request] = *crossing_phase_;
        const double relative = std::remainder(previous, cb::kQuarterTurn);
        const double change = std::remainder(phase - previous, 2 * cb::kPi);
        if (change != 0) {
          const double fraction = -relative / change;
          const double ms = (previous_request + (request - previous_request) * fraction) * 1000;
          if (fraction > 0 && fraction <= 1 && ms >= 0)
            crossings.push_back(static_cast<uint32_t>(std::lround(ms)));
        }
      }
      crossing_phase_ = std::pair{phase, request};
    }
  }
  int finish() {
    int dropped = static_cast<int>(pending_.size() + unlaunched_.size());
    pending_.clear();
    unlaunched_.clear();
    return dropped;
  }
  void launch_due(double now) {
    if (truth.empty() || aims.empty() || shooter.empty())
      return;
    // Truth can overtake queued aims; launching then would fire along a stale one.
    now = std::min({now, shooter.back().t, handled_s_});
    std::vector<Fire> keep;
    for (auto fire : unlaunched_) {
      if (fire.exit > now) {
        keep.push_back(fire);
        continue;
      }
      launcher_.cool(static_cast<uint32_t>(std::lround(fire.exit * 1000)));
      if (!launcher_.record_exit() || !launcher_.powered()) {
        ++launcher_violations;
        continue;
      }
      cb::Vec aim = aims.front().second;
      for (const auto &a : aims)
        if (a.first <= fire.exit)
          aim = a.second;
      auto ours = cb::interpolate(shooter, fire.exit);
      cb::Vec gun = aim - ours.center,
              velocity =
                  cb::kMuzzleSpeed * gun / (gun.norm() + 1e-9) + ours.velocity;
      double range = (truth.back().center - ours.center).norm(),
             speed = velocity.norm();
      pending_.push_back({fire, fire.exit + (range + 1) / speed, range, speed,
                          ours.center, velocity / speed});
    }
    unlaunched_ = std::move(keep);
  }
  void resolve(double now) {
    std::vector<Shot> keep;
    for (const auto &shot : pending_) {
      if (now < shot.impact) {
        keep.push_back(shot);
        continue;
      }
      auto initial =
          cb::interpolate(truth, shot.fire.exit + shot.range / shot.speed);
      auto panels =
          cb::panel_poses(initial.center, cb::rpy(0, 0, initial.yaw), stagger);
      struct Candidate {
        double miss, incidence, t, off;
        int panel;
        cb::Vec ray, pos;
      };
      std::optional<Candidate> any, facing;
      for (int k = 0; k < 4; ++k) {
        double along = (panels[k].pos - shot.origin).dot(shot.dir),
               arrival = shot.fire.exit + std::max(along, 0.) / shot.speed;
        auto pose = cb::interpolate(truth, arrival);
        auto panel =
            cb::panel_poses(pose.center, cb::rpy(0, 0, pose.yaw), stagger)[k];
        along = (panel.pos - shot.origin).dot(shot.dir);
        cb::Vec ray = shot.origin + along * shot.dir,
                to_muzzle = shot.origin - panel.pos;
        double incidence = std::acos(std::clamp(
            panel.normal.dot(to_muzzle / (to_muzzle.norm() + 1e-9)), -1., 1.));
        Candidate c{(panel.pos - ray).norm(),
                    incidence,
                    arrival,
                    cb::off_face(shot.origin, shot.dir, panel),
                    k,
                    ray,
                    panel.pos};
        if (!any || c.miss < any->miss)
          any = c;
        if (incidence <= cb::kExposure &&
            (!facing ||
             std::tie(c.off, c.miss) < std::tie(facing->off, facing->miss)))
          facing = c;
      }
      auto best = facing ? *facing : *any;
      bool hit = facing && best.off == 0;
      misses.push_back(best.miss);
      hits += hit;
      auto miss = best.pos - best.ray;
      cb::Vec right = shot.dir.cross(cb::Vec::UnitZ());
      right /= right.norm() + 1e-9;
      auto before = cb::interpolate(truth, best.t - .02),
           after = cb::interpolate(truth, best.t + .02);
      cb::Vec velocity = (after.center - before.center) / .04;
      double speed = velocity.norm();
      int rotation = static_cast<int>(
          std::floor((cb::interpolate(truth, best.t).yaw - truth.front().yaw) /
                     (2 * cb::kPi)));
      records.push_back(
          {{"t_fire", cb::rounded(shot.fire.exit, 4)},
           {"hit", hit},
           {"miss_m", cb::rounded(best.miss, 4)},
           {"off_face_m", std::isfinite(best.off)
                              ? cb::Json(cb::rounded(best.off, 4))
                              : cb::Json(nullptr)},
           {"panel_right_of_shot_m", cb::rounded(miss.dot(right), 4)},
           {"panel_above_shot_m", cb::rounded(miss.z(), 4)},
           {"panel_ahead_of_shot_m",
            cb::rounded(speed > .05 ? miss.dot(velocity / speed) : 0, 4)},
           {"any_panel_facing", facing.has_value()},
           {"panel", best.panel},
           {"rotation", rotation},
           {"incidence_deg", cb::rounded(best.incidence * 180 / cb::kPi, 1)},
           {"range_m", cb::rounded(shot.range, 3)},
           {"target_vel",
            {cb::rounded(velocity.x(), 3), cb::rounded(velocity.y(), 3)}},
           {"delay_ms", shot.fire.delay}});
      marks_.push_back({now, hit, shot.origin, best.ray});
    }
    pending_ = std::move(keep);
  }
  cb::Json panel_hits() {
    if (records.empty())
      return cb::Json::array();
    int lo = records.front()["rotation"], hi = lo;
    for (const auto &r : records) {
      lo = std::min(lo, r["rotation"].get<int>());
      hi = std::max(hi, r["rotation"].get<int>());
    }
    cb::Json out = cb::Json::array();
    for (int i = lo; i <= hi; ++i)
      out.push_back({0, 0, 0, 0});
    for (const auto &r : records)
      if (r["hit"].get<bool>()) {
        auto &count = out[r["rotation"].get<int>() - lo][r["panel"].get<int>()];
        count = count.get<int>() + 1;
      }
    return out;
  }

private:
  sim::AimProgress aim_progress_;
  double handled_s_ = -1;  // every aim stamped up to here has been handled
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_sub_,
      shooter_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr cv_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr fire_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr tick_sub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr progress_, ready_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  rclcpp::TimerBase::SharedPtr marker_timer_, ready_timer_;
  visualization_msgs::msg::Marker marker(const std::string &name, int type) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "odom";
    m.header.stamp = get_clock()->now();
    m.ns = name;
    m.type = type;
    m.pose.orientation.w = 1;
    m.color.a = 1;
    m.lifetime.nanosec = 500000000;
    return m;
  }
  static geometry_msgs::msg::Point point(const cb::Vec &p) {
    geometry_msgs::msg::Point out;
    out.x = p.x();
    out.y = p.y();
    out.z = p.z();
    return out;
  }
  void publish_markers() {
    using M = visualization_msgs::msg::Marker;
    constexpr double kTraceLifetime = 1.;
    const double now = now_s();
    marks_.erase(std::remove_if(marks_.begin(), marks_.end(), [now](const auto &mark) {
      return now - mark.t >= kTraceLifetime;
    }), marks_.end());
    if (!markers_->get_subscription_count())
      return;

    visualization_msgs::msg::MarkerArray out;
    if (!truth.empty())
      for (int k = 0; k < 4; ++k) {
        auto p = cb::panel_poses(truth.back().center,
                                 cb::rpy(0, 0, truth.back().yaw), stagger)[k];
        auto m = marker("panels", M::CUBE);
        m.id = k;
        m.pose.position = point(p.pos);
        auto q = Eigen::Quaterniond(cb::rpy(
            0,
            -std::atan2(p.normal.z(), std::hypot(p.normal.x(), p.normal.y())),
            std::atan2(p.normal.y(), p.normal.x())));
        m.pose.orientation.x = q.x();
        m.pose.orientation.y = q.y();
        m.pose.orientation.z = q.z();
        m.pose.orientation.w = q.w();
        m.scale.x = .01;
        m.scale.y = cb::kPanelWidth;
        m.scale.z = cb::kPanelHeight;
        m.color.r = .2;
        m.color.g = .4;
        m.color.b = 1;
        out.markers.push_back(m);
      }
    auto aim = marker("aim", M::LINE_LIST);
    aim.scale.x = .005;
    aim.color.r = aim.color.g = aim.color.b = 1;
    if (!aims.empty() && !shooter.empty()) {
      aim.points = {point(shooter.back().center), point(aims.back().second)};
    } else
      aim.action = M::DELETE;
    out.markers.push_back(aim);
    auto flight = marker("in_flight", M::SPHERE_LIST);
    flight.scale.x = flight.scale.y = flight.scale.z = .02;
    flight.color.r = flight.color.g = 1;
    for (const auto &s : pending_) {
      double d = s.speed * (now - s.fire.exit);
      if (d >= 0 && d <= s.range)
        flight.points.push_back(point(s.origin + s.dir * d));
    }
    if (flight.points.empty())
      flight.action = M::DELETE;
    out.markers.push_back(flight);
    auto trace = marker("shot_traces", M::LINE_LIST);
    auto impact = marker("shot_endpoints", M::SPHERE_LIST);
    trace.scale.x = .035;
    impact.scale.x = impact.scale.y = impact.scale.z = .10;
    for (const auto &mark : marks_) {
      std_msgs::msg::ColorRGBA color;
      // RViz's shared line material takes its blend mode from the last vertex.
      color.a = .95F * std::min(1., (kTraceLifetime - (now - mark.t)) / .75);
      color.r = mark.hit ? .15F : 1.F;
      color.g = mark.hit ? 1.F : .2F;
      trace.points.push_back(point(mark.origin));
      trace.points.push_back(point(mark.endpoint));
      trace.colors.insert(trace.colors.end(), 2, color);
      impact.points.push_back(point(mark.endpoint));
      impact.colors.push_back(color);
    }
    if (trace.points.empty())
      trace.action = impact.action = M::DELETE;
    out.markers.push_back(std::move(trace));
    out.markers.push_back(std::move(impact));
    markers_->publish(out);
  }
};

#endif  // SIM__TEST__CV__SHOT_SAMPLER_HPP_
