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

#include "ros_gz_bridge/ros_gz_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include <cstdio>
#include <csignal>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <pthread.h>

namespace {
using ros_gz_bridge::BridgeDirection;

void usage() {
  std::cerr << "usage: gz_bridge TOPIC@ROS_TYPE[GZ_TYPE | TOPIC@ROS_TYPE]GZ_TYPE |\n"
               "                 TOPIC@ROS_TYPE@GZ_TYPE | SERVICE@ros_gz_interfaces/srv/SetEntityPose ...\n"
               "  [ gz to ROS, ] ROS to gz, @ both; ROS arguments such as -r and -p go after --ros-args\n";
}

void add(ros_gz_bridge::RosGzBridge &node, const std::string &spec) {
  const auto at = spec.find('@');
  if (at == std::string::npos || at == 0) {
    throw std::invalid_argument("bridge '" + spec + "' needs TOPIC@TYPE");
  }
  const std::string name = spec.substr(0, at), rest = spec.substr(at + 1);
  const auto split = rest.find_first_of("[]@");
  if (split == std::string::npos) {
    if (rest != "ros_gz_interfaces/srv/SetEntityPose") {
      throw std::invalid_argument("bridge '" + spec + "': unsupported service type");
    }
    node.add_service_bridge(rest, "gz.msgs.Pose", "gz.msgs.Boolean", name);
    return;
  }
  ros_gz_bridge::BridgeConfig config;
  config.ros_topic_name = config.gz_topic_name = name;
  config.ros_type_name = rest.substr(0, split);
  config.gz_type_name = rest.substr(split + 1);
  switch (rest[split]) {
    case '[': config.direction = BridgeDirection::GZ_TO_ROS; break;
    case ']': config.direction = BridgeDirection::ROS_TO_GZ; break;
    default: config.direction = BridgeDirection::BIDIRECTIONAL; break;
  }
  if (config.ros_type_name.empty() || config.gz_type_name.empty()) {
    throw std::invalid_argument("bridge '" + spec + "' needs both types");
  }
  if (config.ros_type_name == "rosgraph_msgs/msg/Clock") {
    // Latched: the last clock at a hold may be the only one that makes a timer runnable.
    config.qos_profile = rclcpp::QoS(1).reliable().transient_local();
    config.publisher_queue_size = 1;
  }
  node.add_bridge(config);
}

// The node is referenced by its own handles, services and heartbeat timer. Without release()
// it outlives run() and holds the context until static destruction.
class Bridge : public ros_gz_bridge::RosGzBridge {
 public:
  using RosGzBridge::RosGzBridge;
  void release() {
    for (const auto &topic : gz_node_->SubscribedTopics()) {
      gz_node_->Unsubscribe(topic);
    }
    heartbeat_timer_.reset();
    services_.clear();
    handles_.clear();
  }
};

// Everything that uses the context must be gone before the caller releases it.
int run(const std::shared_ptr<rclcpp::Context> &context, const std::vector<std::string> &args,
        const sigset_t &stop_signals) {
  std::shared_ptr<Bridge> node;
  int status = 0;
  try {
    rclcpp::NodeOptions node_options;
    node_options.context(context);
    node = std::make_shared<Bridge>(node_options);
    for (size_t i = 1; i < args.size(); ++i) {
      add(*node, args[i]);
    }
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(executor_options);
    executor.add_node(node);
    const timespec no_wait{0, 0};
    while (sigtimedwait(&stop_signals, nullptr, &no_wait) < 0) {
      executor.spin_once(std::chrono::milliseconds(100));
    }
  } catch (const std::exception &e) {
    std::cerr << "gz_bridge: " << e.what() << '\n';
    usage();
    status = 1;
  }
  if (node) node->release();
  return status;
}
}

int main(int argc, char **argv) {
  setvbuf(stdout, nullptr, _IONBF, BUFSIZ);
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  if (pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr) != 0) {
    std::cerr << "gz_bridge: could not block stop signals\n";
    return 1;
  }
  auto context = std::make_shared<rclcpp::Context>();
  context->init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  int status = 1;
  if (args.size() < 2) {
    usage();
  } else {
    status = run(context, args, stop_signals);
  }
  context->shutdown("gz_bridge exit");
  context.reset();
  return status;
}
