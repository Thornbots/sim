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
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "dji_serial_bridge/msg/cv_target.hpp"
#include "dji_serial_bridge/msg/robot_pose.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sim/mcb_aim.hpp"
#include "std_msgs/msg/header.hpp"

namespace
{
using dji_serial_bridge::msg::TargetState;
constexpr uint32_t kMaxCatchupMs = 100;

uint32_t to_ms(const rclcpp::Time & t) {return static_cast<uint32_t>(t.nanoseconds() / 1000000);}
rclcpp::Time to_time(const builtin_interfaces::msg::Time & s, rcl_clock_type_t type)
{
  return rclcpp::Time(s, type);
}
}

class McbAimStandin : public rclcpp::Node
{
public:
  McbAimStandin()
  : Node("mcb_aim_standin")
  {
    sim::mcb_aim::Config config;
    aim::AimTuning & t = config.tuning;
    // A negative number or "firmware" keeps sentry_tuning()'s value.
    const auto mode = declare_parameter("spin_mode", std::string("firmware"));
    if (mode == "chase") {
      t.chase = true;
      t.shot_gating_rad_s = std::numeric_limits<float>::infinity();
      t.chase_settle_s = static_cast<float>(
        declare_parameter("chase_settle_s", static_cast<double>(t.chase_settle_s)));
      t.chase_margin_s = static_cast<float>(
        declare_parameter("chase_margin_s", static_cast<double>(t.chase_margin_s)));
    } else if (mode == "shotgating") {
      t.chase = false;
    } else if (mode != "firmware") {
      throw std::invalid_argument("spin_mode must be firmware, chase or shotgating");
    }
    const double margin = declare_parameter("panel_switch_margin_rad", -1.0);
    if (margin >= 0.0) {t.panel_switch_margin_rad = static_cast<float>(margin);}
    config.shooter_z = declare_parameter("shooter_z", 0.0);
    config.fire_enabled = declare_parameter("fire_enabled", true);
    shooter_vel_lead_ = declare_parameter("shooter_vel_lead", true);
    core_ = std::make_unique<sim::mcb_aim::Standin>(config);
    const auto window = declare_parameter("fire_window_ms", std::vector<int64_t>{});
    if (!window.empty()) {set_firing_window(window);}
    parameters_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "fire_window_ms") {
            try {
              set_firing_window(p.as_integer_array());
            } catch (const std::invalid_argument & e) {
              result.reason = e.what();
              result.successful = false;
            }
          } else if (p.get_name() == "shooter_vel_lead") {
            shooter_vel_lead_ = p.as_bool();
          }
        }
        return result;
      });

    const auto state_topic = declare_parameter("target_state_topic", std::string("/cv/target_state"));
    const auto pose_topic = declare_parameter("pose_topic", std::string("/dji_serial_bridge/pose"));
    const auto idle_topic = declare_parameter("idle_topic", std::string("/cv/target"));
    const auto tick_topic = declare_parameter("tick_topic", std::string(""));
    const auto ack_topic = declare_parameter("state_ack_topic", std::string(""));

    aim_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(sim::mcb_aim::kAimTopic, 10);
    fire_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(sim::mcb_aim::kFireTopic, 100);
    if (!tick_topic.empty()) {tick_pub_ = create_publisher<std_msgs::msg::Header>(tick_topic, 10);}
    if (!ack_topic.empty()) {ack_pub_ = create_publisher<std_msgs::msg::Header>(ack_topic, 100);}
    state_sub_ = create_subscription<TargetState>(
      state_topic, 10, [this](TargetState::ConstSharedPtr m) {on_state(*m);});
    pose_sub_ = create_subscription<dji_serial_bridge::msg::RobotPose>(
      pose_topic, rclcpp::SensorDataQoS(),
      [this](dji_serial_bridge::msg::RobotPose::ConstSharedPtr m) {
        advance(now());
        pose_ = {m->x, m->y, m->vel_x, m->vel_y};
      });
    idle_sub_ = create_subscription<dji_serial_bridge::msg::CVTarget>(
      idle_topic, rclcpp::SensorDataQoS(),
      [this](dji_serial_bridge::msg::CVTarget::ConstSharedPtr m) {
        advance(now());
        core_->on_idle(to_ms(now()), {m->x, m->y, m->z});
      });
    if (declare_parameter("publish_pacing_ready", false)) {
      if (!ack_pub_) {throw std::invalid_argument("pacing readiness requires state_ack_topic");}
      ready_pub_ = create_publisher<std_msgs::msg::Header>(
        "~/pacing_ready", rclcpp::QoS(1).reliable().transient_local());
      ready_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {
        if (state_sub_->get_publisher_count() && ack_pub_->get_subscription_count()) {
          ready_pub_->publish(std_msgs::msg::Header{});
          ready_timer_->cancel();
        }
      });
    }
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.001), [this]() {advance(now());});
    RCLCPP_INFO(get_logger(), "mcb_aim_standin ready: firmware planner, %g s replan, fire %s",
      t.replan_period_s, config.fire_enabled ? "on" : "off");
  }

private:
  void set_firing_window(const std::vector<int64_t> & window)
  {
    if (window.size() != 2 || window[0] < 0 || window[1] < window[0] ||
      window[1] > std::numeric_limits<uint32_t>::max())
    {
      throw std::invalid_argument("fire_window_ms needs ordered uint32 start and stop times");
    }
    core_->set_firing_window(static_cast<uint32_t>(window[0]), static_cast<uint32_t>(window[1]));
  }

  void on_state(const TargetState & s)
  {
    const rclcpp::Time now_t = now();
    advance(now_t);
    auto age = [&](const builtin_interfaces::msg::Time & stamp) {
      const double ms = std::round((now_t - to_time(stamp, now_t.get_clock_type())).seconds() * 1e3);
      return static_cast<float>(std::clamp(ms, 0.0, 65535.0) * 1e-3);
    };
    aim::TargetInput in;
    in.center = {static_cast<float>(s.center.x), static_cast<float>(s.center.y),
      static_cast<float>(s.center.z)};
    in.velocity = {static_cast<float>(s.velocity.x), static_cast<float>(s.velocity.y),
      static_cast<float>(s.velocity.z)};
    in.acceleration = {static_cast<float>(s.acceleration.x), static_cast<float>(s.acceleration.y),
      static_cast<float>(s.acceleration.z)};
    in.panel = {static_cast<float>(s.panel.x), static_cast<float>(s.panel.y),
      static_cast<float>(s.panel.z)};
    in.yaw = s.yaw;
    in.yaw_rate = s.yaw_rate;
    in.radius = {s.radius[0], s.radius[1]};
    in.z_offset = {s.z_offset[0], s.z_offset[1]};
    in.state_age_s = age(s.header.stamp);
    in.detection_age_s = age(s.detection_stamp);
    in.track_id = s.robot_track_id & 0xFFFFu;
    in.confidence = std::round(std::clamp(s.confidence, 0.0f, 1.0f) * 255.0f) / 255.0f;
    in.valid = s.valid;
    in.clear = s.clear;
    core_->on_state(to_ms(now_t), in);
    if (ack_pub_) {ack_pub_->publish(s.header);}
  }

  void advance(const rclcpp::Time & current)
  {
    const uint32_t now_ms = to_ms(current);
    if (!last_tick_ms_ || now_ms - *last_tick_ms_ > kMaxCatchupMs) {
      last_tick_ms_ = now_ms - 1;
    }
    while (*last_tick_ms_ != now_ms) {
      const uint32_t ms = ++*last_tick_ms_;
      const auto lag = std::chrono::nanoseconds(
        static_cast<int64_t>(now_ms - ms) * 1000000 + current.nanoseconds() % 1000000);
      const auto stamp = current - rclcpp::Duration(lag);
      publish_tick(ms, stamp);
    }
  }

  void publish_tick(uint32_t ms, const rclcpp::Time & stamp)
  {
    sim::mcb_aim::Pose pose = pose_;
    if (!shooter_vel_lead_) {
      pose.vel_x = 0.0;
      pose.vel_y = 0.0;
    }
    const auto out = core_->tick(ms, pose);
    if (out.aim) {
      geometry_msgs::msg::PointStamped p;
      p.header.stamp = stamp;
      p.header.frame_id = "odom";
      p.point.x = out.aim->x;
      p.point.y = out.aim->y;
      p.point.z = out.aim->z;
      aim_pub_->publish(p);
    }
    if (out.fire) {
      geometry_msgs::msg::Vector3Stamped f;
      f.header.stamp = stamp;
      f.header.frame_id = "odom";
      f.vector.x = out.fire->latency_s;
      f.vector.y = out.fire->planned_delay_s;
      fire_pub_->publish(f);
    }
    if (tick_pub_) {
      std_msgs::msg::Header tick;
      tick.stamp = stamp;
      tick.frame_id = out.aim ? "odom" : "";
      tick_pub_->publish(tick);
    }
  }

  std::unique_ptr<sim::mcb_aim::Standin> core_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_;
  sim::mcb_aim::Pose pose_;
  bool shooter_vel_lead_ = true;
  std::optional<uint32_t> last_tick_ms_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr aim_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr fire_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr tick_pub_, ack_pub_, ready_pub_;
  rclcpp::Subscription<TargetState>::SharedPtr state_sub_;
  rclcpp::Subscription<dji_serial_bridge::msg::RobotPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<dji_serial_bridge::msg::CVTarget>::SharedPtr idle_sub_;
  rclcpp::TimerBase::SharedPtr timer_, ready_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<McbAimStandin>());
  rclcpp::shutdown();
  return 0;
}
