// Copyright 2026 Thornbots
// Licensed under the Apache License, Version 2.0.

// Lockstep probe: answers each MCB POSE frame once the stack has consumed it. For a
// POSE stamped k it publishes a Header stamped k on `topic` after /odom has
// reached k, as has `/localization/ekf_input` (and the relay's ack, if `relay_topic` is set), and TF `odom_frame <- f` is available at k for every f in `frames`
// (the camera and muzzle chains hang off the same joint states). With `queued_topic` (the EKF's
// `~/queued_stamps`) it also waits for the EKF to have queued a measurement stamped k, so the
// EKF's next tick cannot miss it. It reads only
// stamps, never wall time. Each input answers at once, since physics waits on it; a wall timer
// also polls, for TF and so a held sim clock cannot stall it.

#include <chrono>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <dji_serial_bridge/msg/robot_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{
class PoseConsumed : public rclcpp::Node
{
public:
  PoseConsumed()
  : Node("pose_consumed", rclcpp::NodeOptions().parameter_overrides(
      {rclcpp::Parameter("use_sim_time", true)}))
  {
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    frames_ = declare_parameter("frames", std::vector<std::string>{"camera", "muzzle"});
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    pub_ = create_publisher<std_msgs::msg::Header>(
      declare_parameter("topic", std::string("/sim/e2e/pose_consumed")), rclcpp::QoS(100).reliable());
    pose_sub_ = create_subscription<dji_serial_bridge::msg::RobotPose>(
      "/dji_serial_bridge/pose", rclcpp::QoS(100).best_effort(),
      [this](dji_serial_bridge::msg::RobotPose::ConstSharedPtr m) {
        const int64_t ns = rclcpp::Time(m->header.stamp).nanoseconds();
        pending_.push_back(ns);
        poll();
      });
    input_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/ekf_input", 100, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        input_ns_ = std::max(input_ns_, rclcpp::Time(m->header.stamp).nanoseconds());
        poll();
      });
    const auto queued_topic = declare_parameter("queued_topic", std::string(""));
    if (!queued_topic.empty()) {
      queued_sub_ = create_subscription<std_msgs::msg::Header>(
        queued_topic, rclcpp::QoS(1000).reliable(), [this](std_msgs::msg::Header::ConstSharedPtr m) {
          queued_ns_ = std::max(queued_ns_, rclcpp::Time(m->stamp).nanoseconds());
          poll();
        });
    } else {
      queued_ns_ = std::numeric_limits<int64_t>::max();
    }
    const auto relay_topic = declare_parameter("relay_topic", std::string(""));
    if (!relay_topic.empty()) {
      relay_sub_ = create_subscription<std_msgs::msg::Header>(
        relay_topic, rclcpp::QoS(100).reliable(), [this](std_msgs::msg::Header::ConstSharedPtr m) {
          relay_ns_ = std::max(relay_ns_, rclcpp::Time(m->stamp).nanoseconds());
          poll();
        });
    } else {
      relay_ns_ = std::numeric_limits<int64_t>::max();
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 100, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        odom_ns_ = std::max(odom_ns_, rclcpp::Time(m->header.stamp).nanoseconds());
        poll();
      });
    const auto ready_topic = declare_parameter("boot_ready_topic", std::string(""));
    if (!ready_topic.empty()) {
      boot_ready_pub_ = create_publisher<std_msgs::msg::Header>(
        ready_topic, rclcpp::QoS(1).reliable().transient_local());
      ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/localization/odom", 1, [](nav_msgs::msg::Odometry::ConstSharedPtr) {});
      ekf_client_ = create_client<rcl_interfaces::srv::GetParameters>(
        declare_parameter("ekf_node", std::string("/ekf_filter_node")) + "/get_parameters");
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {poll();});
  }

private:
  void poll()
  {
    // The EKF advertises its output after wiring its inputs and after a nonzero clock.
    // Node discovery alone can see it while it's still blocked on that first clock.
    // It creates its tick timer after that output, and a clock released in between moves
    // every tick late: the first is never answered. It spins, and so answers a request,
    // only once the timer exists.
    if (ekf_sub_ && ekf_spinning() && now().nanoseconds() > 0 && ekf_sub_->get_publisher_count() > 0 &&
      pose_sub_->get_publisher_count() > 0 && odom_sub_->get_publisher_count() > 0 &&
      input_sub_->get_publisher_count() > 0 &&
      (!queued_sub_ || queued_sub_->get_publisher_count() > 0) &&
      (!relay_sub_ || relay_sub_->get_publisher_count() > 0))
    {
      std_msgs::msg::Header ready;
      ready.stamp = now();
      boot_ready_pub_->publish(ready);
      ekf_sub_.reset();
    }
    while (!pending_.empty() && odom_ns_ >= pending_.front() && input_ns_ >= pending_.front() &&
      relay_ns_ >= pending_.front() && queued_ns_ >= pending_.front()) {
      const rclcpp::Time at(pending_.front(), RCL_ROS_TIME);
      bool ready = true;
      std::string missing;
      for (const auto & frame : frames_) {
        std::string error;
        if (!tf_buffer_->canTransform(odom_frame_, frame, at, rclcpp::Duration(0, 0), &error)) {
          ready = false;
          missing += " " + frame + ": " + error;
        }
      }
      if (!ready) {
        report_wait("TF" + missing);
        return;
      }
      std_msgs::msg::Header h;
      h.stamp = at;
      pub_->publish(h);
      pending_.pop_front();
      waiting_since_.reset();
    }
    if (!pending_.empty()) {
      report_wait("inputs: odom " + std::to_string(odom_ns_) + " ekf_input " +
        std::to_string(input_ns_) + " relay " + std::to_string(relay_ns_) + " queued " +
        std::to_string(queued_ns_));
    }
  }

  bool ekf_spinning()
  {
    const auto wall = std::chrono::steady_clock::now();
    if (!ekf_spinning_ && ekf_client_->service_is_ready() && wall >= ask_again_) {
      ask_again_ = wall + std::chrono::milliseconds(200);
      ekf_client_->prune_pending_requests();
      ekf_client_->async_send_request(
        std::make_shared<rcl_interfaces::srv::GetParameters::Request>(),
        [this](rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture) {
          ekf_spinning_ = true;
        });
    }
    return ekf_spinning_;
  }

  // Names what still holds the oldest POSE once it has waited 5 s of wall time.
  void report_wait(const std::string & what)
  {
    const auto wall = std::chrono::steady_clock::now();
    if (!waiting_since_ || waiting_for_ != pending_.front()) {
      waiting_since_ = wall;
      waiting_for_ = pending_.front();
      reported_ = false;
    }
    if (!reported_ && wall - *waiting_since_ > std::chrono::seconds(5)) {
      reported_ = true;
      RCLCPP_WARN(get_logger(), "POSE %.3f s unconsumed after 5 s; waiting on %s",
        pending_.front() * 1e-9, what.c_str());
    }
  }

  std::string odom_frame_;
  std::vector<std::string> frames_;
  std::deque<int64_t> pending_;
  int64_t odom_ns_ = 0, input_ns_ = 0, relay_ns_ = 0, queued_ns_ = 0;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_, boot_ready_pub_;
  rclcpp::Subscription<dji_serial_bridge::msg::RobotPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, input_sub_, ekf_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr relay_sub_, queued_sub_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr ekf_client_;
  std::chrono::steady_clock::time_point ask_again_{};
  bool ekf_spinning_ = false;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<std::chrono::steady_clock::time_point> waiting_since_;
  int64_t waiting_for_ = 0;
  bool reported_ = false;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PoseConsumed>());
  rclcpp::shutdown();
  return 0;
}
