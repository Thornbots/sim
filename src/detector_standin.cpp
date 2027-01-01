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
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <dji_serial_bridge/msg/panel_detection_array.hpp>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include "sim/keyed_noise.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/header.hpp>
#include <urdf/model.h>

#include "sim/detector_stats.hpp"
#include "sim/panel_view.hpp"

namespace sim
{

namespace
{

Eigen::Isometry3d to_iso(const urdf::Pose & p)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  out.linear() = Eigen::Quaterniond(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z)
    .toRotationMatrix();
  return out;
}

Eigen::Isometry3d to_iso(const gz::msgs::Pose & p)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = Eigen::Vector3d(p.position().x(), p.position().y(), p.position().z());
  const auto & q = p.orientation();
  out.linear() = Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z()).toRotationMatrix();
  return out;
}

Eigen::Isometry3d link_in(
  const urdf::Model & model, const std::string & link, const std::string & ancestor)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  auto l = model.getLink(link);
  while (l && l->name != ancestor) {
    if (!l->parent_joint) {
      throw std::runtime_error(link + " is not under " + ancestor);
    }
    out = to_iso(l->parent_joint->parent_to_joint_origin_transform) * out;
    l = model.getLink(l->parent_joint->parent_link_name);
  }
  if (!l) {
    throw std::runtime_error("no link " + link + " in robot_description");
  }
  return out;
}

struct Sample
{
  double t;
  Eigen::Isometry3d world_T_root;
  Eigen::Isometry3d root_T_head_pitch;
};

}

class DetectorStandin : public rclcpp::Node
{
public:
  explicit DetectorStandin(const rclcpp::NodeOptions & options)
  : Node("detector_standin", options)
  {
    our_model_ = declare_parameter("our_model", "sentry");
    opponents_ = declare_parameter("opponents", std::vector<std::string>{"opponent_0"});
    class_ids_ = declare_parameter("class_ids", std::vector<int64_t>{6});
    half_angle_ = declare_parameter("exposure_half_angle_deg", 72.5) * M_PI / 180.0;
    score_ = declare_parameter("score", 0.9);
    if (!std::isfinite(score_) || score_ < 0 || score_ > 1) {
      throw std::invalid_argument("score must be a finite confidence in [0, 1]");
    }
    // negative: never
    declare_parameter("hidden_from_s", -1.0);
    frame_id_ = declare_parameter("frame_id", "camera");
    depth_coeff_ = declare_parameter("noise_depth_range_coeff", 0.0);
    lateral_rad_ = declare_parameter("noise_lateral_rad", 0.0);
    seed_ = static_cast<uint64_t>(declare_parameter("seed", 0));
    const auto stats = declare_parameter("detector_stats", std::string());
    const double confidence = declare_parameter("detector_confidence", 0.35);
    if (!stats.empty()) {
      stats_ = load_detector_stats(stats, confidence);
    }
    const int w = declare_parameter("image_width", 640);
    const int h = declare_parameter("image_height", 480);
    const double f = w / 2.0 / std::tan(declare_parameter("horizontal_fov", 1.5184) / 2.0);
    k_ = Intrinsics{f, f, w / 2.0, h / 2.0, w, h};
    max_range_ = declare_parameter("max_range_m", 10.0);
    if (class_ids_.size() != opponents_.size()) {
      throw std::invalid_argument("class_ids needs one entry per opponent");
    }

    urdf::Model model;
    if (!model.initString(declare_parameter("robot_description", std::string()))) {
      throw std::invalid_argument("robot_description is not a URDF");
    }
    head_pitch_T_camera_ = link_in(model, "camera", "head_pitch");
    for (const auto & [name, link] : model.links_) {
      if (name.rfind("armor_", 0) == 0) {
        root_T_panels_.push_back(link_in(model, name, "root"));
        auto box = std::dynamic_pointer_cast<urdf::Box>(link->visual->geometry);
        panel_w_ = box->dim.y;
        panel_h_ = box->dim.z;
      }
    }
    if (root_T_panels_.empty()) {
      throw std::invalid_argument("robot_description has no armor_* links");
    }

    pub_ = create_publisher<dji_serial_bridge::msg::PanelDetectionArray>(
      "/cv/panel_detections", 10);
    if (declare_parameter("match_referee", false)) {
      referee_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/sim/match/referee", rclcpp::QoS(1).reliable().transient_local(),
        [this](const diagnostic_msgs::msg::DiagnosticArray & msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          for (const auto & status : msg.status) {
            if (status.message == "defeated" &&
              std::find(opponents_.begin(), opponents_.end(), status.name) != opponents_.end())
            {
              defeated_from_.try_emplace(status.name, msg.header.stamp);
            }
          }
          drain();
        });
    }
    rate_hz_ = declare_parameter("rate_hz", 60.0);
    deterministic_ = declare_parameter("deterministic_epoch_zero", false);
    if (deterministic_) {
      if (!std::isfinite(rate_hz_) || rate_hz_ <= 0.0 || rate_hz_ > 1000.0) {
        throw std::invalid_argument("deterministic rate_hz must be in (0, 1000]");
      }
      if (!get_parameter("use_sim_time").as_bool()) {
        throw std::invalid_argument("deterministic_epoch_zero requires use_sim_time");
      }
      ready_pub_ = create_publisher<std_msgs::msg::Header>(
        "~/ready", rclcpp::QoS(1).reliable().transient_local());
      consumed_pub_ = create_publisher<std_msgs::msg::Header>("~/consumed", 10);
      clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::ClockQoS(),
        [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {init_clock(*msg);});
    } else {
      timer_ = create_timer(std::chrono::duration<double>(1.0 / rate_hz_), [this]() {
          std::lock_guard<std::mutex> lock(mutex_);
          pending_.push_back(now());
          if (pending_.size() > kMaxPending) {
            pending_.pop_front();
          }
          drain();
        });
    }

    // Gazebo callbacks only store truth: publishing from one can race the ROS node's destruction.
    drain_timer_ = create_wall_timer(std::chrono::milliseconds(1), [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        drain();
      });
    std::vector<std::string> models = opponents_;
    models.push_back(our_model_);
    for (const auto & name : models) {
      history_[name];
      gz_.Subscribe<gz::msgs::Pose_V>(
        "/model/" + name + "/pose",
        [this, name](const gz::msgs::Pose_V & m) {on_pose(name, m);});
    }
    RCLCPP_INFO(
      get_logger(), "detector_standin: %zu opponents, %zu panels each (%.3f x %.3f m)",
      opponents_.size(), root_T_panels_.size(), panel_w_, panel_h_);
  }

private:
  static constexpr uint64_t kStatsSalt = 0x5d1f00d5ULL;
  static constexpr size_t kMaxPending = 10;
  static constexpr size_t kMaxHistory = 250;  // 1 s at gz's 250 Hz

  void fail(const char * reason)
  {
    failed_ = true;
    if (timer_) {
      timer_->cancel();
    }
    RCLCPP_ERROR(get_logger(), "deterministic detector failed: %s", reason);
  }

  void init_clock(const rosgraph_msgs::msg::Clock & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failed_ || timer_) {
      return;
    }
    if (msg.clock.sec != 0 || msg.clock.nanosec != 0 || now().nanoseconds() != 0) {
      fail("epoch zero missed");
      return;
    }
    timer_ = create_timer(std::chrono::milliseconds(1), [this]() {tick();});
    if (now().nanoseconds() != 0) {
      fail("clock advanced while initializing timer");
      return;
    }
    std_msgs::msg::Header ready;
    ready.frame_id = frame_id_;
    ready_pub_->publish(ready);
  }

  void tick()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failed_) {
      return;
    }
    const auto current = now().nanoseconds();
    if (current < last_clock_ns_) {
      fail("clock moved backwards");
      return;
    }
    last_clock_ns_ = current;
    while (true) {
      const int64_t scheduled = static_cast<int64_t>(
        std::ceil(static_cast<double>(next_tick_) * 1000.0 / rate_hz_)) * 1000000;
      if (scheduled > current) {
        break;
      }
      if (pending_.size() == kMaxPending) {
        fail("pending tick queue overflow");
        return;
      }
      pending_.emplace_back(scheduled, RCL_ROS_TIME);
      ++next_tick_;
      drain();
      if (failed_) {
        return;
      }
    }
  }

  void on_pose(const std::string & name, const gz::msgs::Pose_V & m)
  {
    std::optional<Eigen::Isometry3d> world_T_model, model_T_root, model_T_head_pitch;
    double t = 0.0;
    for (const auto & p : m.pose()) {
      if (p.name() == name) {
        world_T_model = to_iso(p);
        t = p.header().stamp().sec() + p.header().stamp().nsec() * 1e-9;
      } else if (p.name() == name + "::root") {
        model_T_root = to_iso(p);
      } else if (p.name() == name + "::head_pitch") {
        model_T_head_pitch = to_iso(p);
      }
    }
    if (!world_T_model || !model_T_root || !model_T_head_pitch) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    auto & h = history_[name];
    if (!h.empty() && t <= h.back().t) {
      h.clear();
    }
    h.push_back(Sample{t, *world_T_model * *model_T_root,
        model_T_root->inverse() * *model_T_head_pitch});
    if (h.size() > kMaxHistory) {
      h.pop_front();
    }
  }

  enum class At { kWait, kGone, kOk };

  At sample_at(const std::string & name, double t, Sample & out) const
  {
    const auto & h = history_.at(name);
    if (h.empty() || h.back().t < t) {
      return At::kWait;
    }
    if (h.front().t > t) {
      return At::kGone;
    }
    size_t i = 1;
    while (i < h.size() && h[i].t < t) {
      ++i;
    }
    const Sample & b = h[std::min(i, h.size() - 1)];
    const Sample & a = h[i - 1];
    out = Sample{t, interpolate(a.t, a.world_T_root, b.t, b.world_T_root, t),
      interpolate(a.t, a.root_T_head_pitch, b.t, b.root_T_head_pitch, t)};
    return At::kOk;
  }

  void drain()
  {
    if (failed_) {
      return;
    }
    while (!pending_.empty()) {
      const rclcpp::Time stamp = pending_.front();
      const double t = stamp.seconds();
      Sample ours;
      std::vector<std::optional<Sample>> theirs(opponents_.size());
      At at = sample_at(our_model_, t, ours);
      for (size_t i = 0; i < opponents_.size() && at == At::kOk; ++i) {
        const auto defeated = defeated_from_.find(opponents_[i]);
        if (defeated == defeated_from_.end() || stamp < defeated->second) {
          at = sample_at(opponents_[i], t, theirs[i].emplace());
        }
      }
      if (at == At::kWait) {
        return;
      }
      if (at == At::kOk) {
        publish(stamp, ours, theirs);
        if (deterministic_) {
          std_msgs::msg::Header consumed;
          consumed.stamp = stamp;
          consumed.frame_id = frame_id_;
          consumed_pub_->publish(consumed);
        }
      } else if (deterministic_) {
        fail("truth history no longer covers a pending tick");
        return;
      }
      pending_.pop_front();
    }
  }

  // Publish empty frames too: downstream timeouts depend on the rate.
  void publish(
    const rclcpp::Time & stamp, const Sample & ours,
    const std::vector<std::optional<Sample>> & theirs)
  {
    const Eigen::Isometry3d camera_T_world =
      (ours.world_T_root * ours.root_T_head_pitch * head_pitch_T_camera_).inverse();
    dji_serial_bridge::msg::PanelDetectionArray out;
    out.header.stamp = stamp;
    out.header.frame_id = frame_id_;
    const double hidden_from = get_parameter("hidden_from_s").as_double();
    for (size_t i = 0; i < theirs.size(); ++i) {
      if (hidden_from >= 0 && stamp.seconds() >= hidden_from) {
        break;
      }
      if (!theirs[i]) {
        continue;
      }
      size_t panel_index = 0;
      for (const auto & root_T_panel : root_T_panels_) {
        const size_t panel = panel_index++;
        const Eigen::Isometry3d camera_T_panel =
          camera_T_world * theirs[i]->world_T_root * root_T_panel;
        const Eigen::Vector3d centre = camera_T_panel.translation();
        if (centre.norm() > max_range_ ||
          !view_panel(camera_T_panel, panel_w_, panel_h_, k_, half_angle_))
        {
          continue;
        }
        Eigen::Vector3d shift = ray_noise(centre, stamp.nanoseconds(), i, panel);
        int class_id = static_cast<int>(class_ids_[i]);
        if (stats_) {
          std::mt19937_64 rng(
            noise_key(seed_ ^ kStatsSalt, i, stamp.nanoseconds(), panel));
          const auto draw = draw_detection(*stats_, centre.norm(), class_id, rng);
          if (!draw.found) {
            continue;
          }
          class_id = draw.class_id;
          shift += shift_bearing(centre, draw.centre_rad()) - centre;
        }
        dji_serial_bridge::msg::PanelDetection d;
        d.header = out.header;
        const auto corners = panel_corners(camera_T_panel, panel_w_, panel_h_);
        for (size_t c = 0; c < 4; ++c) {
          d.corners[c] = to_point(corners[c] + shift);
        }
        d.center = to_point(centre + shift);
        d.depth_m = static_cast<float>(centre.x() + shift.x());
        d.confidence = static_cast<float>(score_);
        d.class_id = class_id;
        out.detections.push_back(d);
      }
    }
    if (stats_ && !(hidden_from >= 0 && stamp.seconds() >= hidden_from)) {
      std::mt19937_64 rng(noise_key(seed_ ^ kStatsSalt, theirs.size(), stamp.nanoseconds()));
      const double hfov = 2.0 * std::atan(k_.width / (2.0 * k_.fx));
      const double vfov = 2.0 * std::atan(k_.height / (2.0 * k_.fy));
      for (const auto & wrong : draw_false_detections(*stats_, rng)) {
        dji_serial_bridge::msg::PanelDetection d;
        d.header = out.header;
        fill_false_detection(d, false_position(wrong, hfov, vfov), panel_w_, panel_h_);
        d.confidence = static_cast<float>(score_);
        d.class_id = wrong.class_id;
        out.detections.push_back(d);
      }
    }
    pub_->publish(out);
  }

  Eigen::Vector3d ray_noise(
    const Eigen::Vector3d & p, int64_t stamp_ns, size_t opponent, size_t panel)
  {
    const double r = p.norm();
    if (r <= 0.0 || (depth_coeff_ <= 0.0 && lateral_rad_ <= 0.0)) {
      return Eigen::Vector3d::Zero();
    }
    const Eigen::Vector3d along = p / r;
    const Eigen::Vector3d side = along.cross(Eigen::Vector3d::UnitZ()).normalized();
    const Eigen::Vector3d up = side.cross(along);
    std::mt19937_64 rng(sim::noise_key(seed_, opponent, stamp_ns, panel));
    std::normal_distribution<double> n(0.0, 1.0);
    const double depth = n(rng);
    const double horizontal = n(rng);
    const double vertical = n(rng);
    return along * (depth_coeff_ * r * r * depth) +
           (side * horizontal + up * vertical) * (lateral_rad_ * r);
  }

  static geometry_msgs::msg::Point32 to_point(const Eigen::Vector3d & p)
  {
    geometry_msgs::msg::Point32 out;
    out.x = static_cast<float>(p.x());
    out.y = static_cast<float>(p.y());
    out.z = static_cast<float>(p.z());
    return out;
  }

  std::string our_model_, frame_id_;
  std::vector<std::string> opponents_;
  std::vector<int64_t> class_ids_;
  double half_angle_, score_, depth_coeff_, lateral_rad_, max_range_;
  Intrinsics k_;
  std::optional<DetectorStats> stats_;
  uint64_t seed_ = 0;
  Eigen::Isometry3d head_pitch_T_camera_;
  std::vector<Eigen::Isometry3d> root_T_panels_;
  double panel_w_ = 0.0, panel_h_ = 0.0;

  std::mutex mutex_;
  std::deque<rclcpp::Time> pending_;
  std::map<std::string, std::deque<Sample>> history_;
  std::map<std::string, rclcpp::Time> defeated_from_;

  rclcpp::Publisher<dji_serial_bridge::msg::PanelDetectionArray>::SharedPtr pub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr referee_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool deterministic_ = false, failed_ = false;
  double rate_hz_ = 60.0;
  int64_t next_tick_ = 1, last_clock_ns_ = 0;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr ready_pub_, consumed_pub_;
  rclcpp::TimerBase::SharedPtr drain_timer_;
  gz::transport::Node gz_;  // Destroy subscriptions before the state their callbacks use.
};

}

RCLCPP_COMPONENTS_REGISTER_NODE(sim::DetectorStandin)
