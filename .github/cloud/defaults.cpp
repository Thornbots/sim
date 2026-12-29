// Drives point_to_cv_target with default parameters through 1000 s of scripted targets,
// hits, team changes and gun motion, and prints every point it sends, bit for bit.
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>

#include "thornbots_pkg/point_to_cv_target_node.hpp"

class Probe : public thornbots_pkg::PointToCvTarget
{
public:
  explicit Probe(const rclcpp::NodeOptions & o) : PointToCvTarget(o)
  {
    send_target_ = [this](const dji_serial_bridge::msg::CVTarget & m) {
        std::printf("%ld %a %a %a %d %s\n", now_ns, m.x, m.y, m.z, m.turn_to_hit,
          m.header.frame_id.c_str());
      };
  }
  using PointToCvTarget::on_publish_tick;
  using PointToCvTarget::on_ref_sys;
  using PointToCvTarget::on_target_state;
  void link(const std::string & parent, const std::string & child, double x, double y, double yaw)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = parent;
    tf.child_frame_id = child;
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.rotation.z = std::sin(yaw / 2);
    tf.transform.rotation.w = std::cos(yaw / 2);
    tf_buffer_->setTransform(tf, "test", true);
  }
  rclcpp::Time clock_now() const override {return rclcpp::Time(now_ns, RCL_ROS_TIME);}
  int64_t now_ns{1000000000};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.append_parameter_override("red_start_x", -2.7);
  options.append_parameter_override("red_start_y", 0.6);
  options.append_parameter_override("blue_start_x", 4.1);
  options.append_parameter_override("blue_start_y", -1.2);
  Probe node(options);
  std::mt19937 rng(23);
  const auto unit = [&rng]() {return rng() / 4294967296.0;};
  bool blue = false, tracking = false;
  for (int i = 0; i < 40000; ++i) {
    node.now_ns += 25000000;
    const double t = node.now_ns * 1e-9;
    node.link("odom", "muzzle", std::sin(0.1 * t), std::cos(0.13 * t), 0.4 * std::sin(0.3 * t));
    node.link("nav_odom", "odom", -2.7 + 0.01 * std::sin(t), 0.6, 0.0);
    if (unit() < 0.004) {tracking = !tracking;}
    if (tracking && i % 3 == 0) {
      auto state = std::make_shared<dji_serial_bridge::msg::TargetState>();
      state->header.stamp = rclcpp::Time(node.now_ns - 20000000);
      state->header.frame_id = "odom";
      state->valid = unit() < 0.9;
      state->clear = !state->valid && unit() < 0.3;
      state->center.x = 6 * unit() - 3;
      state->center.y = 6 * unit() - 3;
      state->center.z = 0.5 * unit();
      node.on_target_state(state);
    }
    if (i % 4 == 0) {
      if (unit() < 0.0005) {blue = !blue;}
      dji_serial_bridge::msg::RefSysStatus ref;
      ref.header.stamp = rclcpp::Time(node.now_ns);
      ref.robot_id = blue ? 107 : 7;
      ref.is_on_blue_team = blue;
      ref.delta_angle_got_hit_in = unit() < 0.01 ? 1.0F : 123.0F;
      node.on_ref_sys(ref);
    }
    node.on_publish_tick();
  }
  rclcpp::shutdown();
}
