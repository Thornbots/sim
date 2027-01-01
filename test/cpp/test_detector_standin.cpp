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
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <unistd.h>
#include <chrono>
#include <functional>
#include <thread>
#include <optional>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <dji_serial_bridge/msg/panel_detection_array.hpp>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <std_msgs/msg/header.hpp>

#include <gtest/gtest.h>
#include <rosgraph_msgs/msg/clock.hpp>


namespace
{
using namespace std::chrono_literals;
const char * kRobot = R"(<robot name="test">
<link name="root"/><link name="head_pitch"/><link name="camera"/>
<link name="armor_front"><visual><geometry><box size="0.01 0.2 0.1"/></geometry></visual></link>
<joint name="head" type="fixed"><parent link="root"/><child link="head_pitch"/></joint>
<joint name="camera_joint" type="fixed"><parent link="head_pitch"/><child link="camera"/></joint>
<joint name="armor_joint" type="fixed"><parent link="root"/><child link="armor_front"/></joint>
</robot>)";

class DetectorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    loader = std::make_unique<class_loader::ClassLoader>(DETECTOR_LIBRARY);
    observer = std::make_shared<rclcpp::Node>("detector_test_observer");
    clock = observer->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    ready_sub = observer->create_subscription<std_msgs::msg::Header>(
      "/detector_standin/ready", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Header::ConstSharedPtr) {++ready;});
    ack_sub = observer->create_subscription<std_msgs::msg::Header>(
      "/detector_standin/consumed", 10,
      [this](std_msgs::msg::Header::ConstSharedPtr m) {acks.push_back(m->stamp.nanosec);});
    out_sub = observer->create_subscription<dji_serial_bridge::msg::PanelDetectionArray>(
      "/cv/panel_detections", 10,
      [this](dji_serial_bridge::msg::PanelDetectionArray::ConstSharedPtr m) {
        outputs.push_back(m->header.stamp.nanosec);
        detection_counts.push_back(m->detections.size());
        for (const auto & detection : m->detections) {
          confidences.push_back(detection.confidence);
          classes.push_back(detection.class_id);
        }
      });
    ours = gz.Advertise<gz::msgs::Pose_V>("/model/sentry/pose");
    theirs = gz.Advertise<gz::msgs::Pose_V>("/model/opponent_0/pose");
    executor->add_node(observer);
  }
  void TearDown() override
  {
    if (detector) {executor->remove_node(detector->get_node_base_interface()); detector.reset();}
    factory.reset();
    loader.reset();
    executor->remove_node(observer);
    observer.reset();
    executor.reset();
    rclcpp::shutdown();
  }
  void start(bool deterministic, double hidden_from = -1.0, bool match_referee = false,
    const std::string & stats = "")
  {
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> params{rclcpp::Parameter("use_sim_time", true),
      rclcpp::Parameter("robot_description", std::string(kRobot)),
      rclcpp::Parameter("hidden_from_s", hidden_from),
      rclcpp::Parameter("deterministic_epoch_zero", deterministic),
      rclcpp::Parameter("match_referee", match_referee),
      rclcpp::Parameter("detector_stats", stats)};
    if (match_referee) {
      params.emplace_back("opponents", std::vector<std::string>{"opponent_0", "opponent_1"});
      params.emplace_back("class_ids", std::vector<int64_t>{6, 7});
    }
    options.parameter_overrides(params);
    auto classes = loader->getAvailableClasses<rclcpp_components::NodeFactory>();
    ASSERT_EQ(classes.size(), 1u);
    factory = loader->createInstance<rclcpp_components::NodeFactory>(classes.front());
    detector.emplace(factory->create_node_instance(options));
    executor->add_node(detector->get_node_base_interface());
    ASSERT_TRUE(wait([this, deterministic] {return clock->get_subscription_count() >= (deterministic ? 2u : 1u);}, 3s));
  }
  bool wait(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 1500ms)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    do {
      executor->spin_some();
      if (condition()) {return true;}
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < end);
    return false;
  }
  void time(uint32_t ns)
  {
    rosgraph_msgs::msg::Clock m;
    m.clock.nanosec = ns;
    clock->publish(m);
  }
  void pose(gz::transport::Node::Publisher & pub, const std::string & name, int ns,
    bool visible_opponent = false)
  {
    gz::msgs::Pose_V msg;
    for (const auto & part : {name, name + "::root", name + "::head_pitch"}) {
      auto * p = msg.add_pose();
      p->set_name(part);
      p->mutable_orientation()->set_w(1.0);
      if (visible_opponent && part == name) {
        p->mutable_position()->set_x(2.0);
        p->mutable_orientation()->set_w(0.0);
        p->mutable_orientation()->set_z(1.0);
      }
      p->mutable_header()->mutable_stamp()->set_nsec(ns);
    }
    pub.Publish(msg);
  }
  std::shared_ptr<rclcpp::Node> observer;
  std::unique_ptr<class_loader::ClassLoader> loader;
  std::shared_ptr<rclcpp_components::NodeFactory> factory;
  std::optional<rclcpp_components::NodeInstanceWrapper> detector;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr ready_sub, ack_sub;
  rclcpp::Subscription<dji_serial_bridge::msg::PanelDetectionArray>::SharedPtr out_sub;
  gz::transport::Node gz;
  gz::transport::Node::Publisher ours, theirs;
  int ready = 0;
  std::vector<uint32_t> acks, outputs;
  std::vector<size_t> detection_counts;
  std::vector<float> confidences;
  std::vector<int32_t> classes;
};

TEST_F(DetectorTest, EpochZeroWaitsForTruthAndAcknowledgesScheduledTick)
{
  start(true);
  time(0);
  ASSERT_TRUE(wait([this] {return ready == 1;}));
  time(17000000);
  EXPECT_FALSE(wait([this] {return !acks.empty();}, 200ms));
  ASSERT_TRUE(wait([this] {return ours.HasConnections() && theirs.HasConnections();}));
  pose(ours, "sentry", 0);
  pose(theirs, "opponent_0", 0);
  pose(ours, "sentry", 17000000);
  pose(theirs, "opponent_0", 17000000);
  ASSERT_TRUE(wait([this] {return !acks.empty() && !outputs.empty();}));
  EXPECT_EQ(acks.front(), 17000000u);
  EXPECT_EQ(outputs.front(), 17000000u);
  EXPECT_EQ(detection_counts.front(), 0u);
  pose(ours, "sentry", 34000000);
  pose(theirs, "opponent_0", 34000000);
  time(33000000);
  EXPECT_FALSE(wait([this] {return acks.size() > 1;}, 100ms));
  time(34000000);
  ASSERT_TRUE(wait([this] {return acks.size() == 2 && outputs.size() == 2;}));
  EXPECT_EQ(acks.back(), 34000000u);
  EXPECT_EQ(outputs.back(), 34000000u);
  pose(ours, "sentry", 50000000);
  pose(theirs, "opponent_0", 50000000);
  time(50000000);
  ASSERT_TRUE(wait([this] {return acks.size() == 3 && outputs.size() == 3;}));
  EXPECT_EQ(acks.back(), 50000000u);
  EXPECT_EQ(outputs.back(), 50000000u);
}

TEST_F(DetectorTest, DisappearanceUsesCaptureTimeAndStillAcknowledgesEmptyFrames)
{
  start(true, .034);
  time(0);
  ASSERT_TRUE(wait([this] {return ready == 1;}));
  ASSERT_TRUE(wait([this] {return ours.HasConnections() && theirs.HasConnections();}));
  pose(ours, "sentry", 0);
  pose(theirs, "opponent_0", 0, true);
  pose(ours, "sentry", 50000000);
  pose(theirs, "opponent_0", 50000000, true);
  time(17000000);
  ASSERT_TRUE(wait([this] {return outputs.size() == 1 && acks.size() == 1;}));
  ASSERT_EQ(detection_counts.front(), 1u);
  ASSERT_EQ(confidences.size(), 1u);
  EXPECT_FLOAT_EQ(confidences.front(), .9f);
  time(34000000);
  ASSERT_TRUE(wait([this] {return outputs.size() == 2 && acks.size() == 2;}));
  EXPECT_EQ(detection_counts.back(), 0u);
  EXPECT_EQ(outputs.back(), 34000000u);
  EXPECT_EQ(acks.back(), outputs.back());
  time(50000000);
  ASSERT_TRUE(wait([this] {return outputs.size() == 3 && acks.size() == 3;}));
  EXPECT_EQ(detection_counts.back(), 0u);
}

TEST_F(DetectorTest, StatsDropPanelsAndStillAcknowledgeEveryFrame)
{
  const std::string path = "/tmp/detector_stats_" + std::to_string(getpid()) + ".json";
  std::ofstream(path) << R"({"recall": 0.5, "klass": 0.5, "images": 1, "false": 0})";
  start(true, -1.0, false, path);
  std::remove(path.c_str());
  time(0);
  ASSERT_TRUE(wait([this] {return ready == 1;}));
  ASSERT_TRUE(wait([this] {return ours.HasConnections() && theirs.HasConnections();}));
  pose(ours, "sentry", 0);
  pose(theirs, "opponent_0", 0, true);
  pose(ours, "sentry", 900000000);
  pose(theirs, "opponent_0", 900000000, true);
  for (size_t frame = 1; frame <= 50; ++frame) {
    time(static_cast<uint32_t>(std::ceil(frame * 1000.0 / 60.0)) * 1000000u);
    ASSERT_TRUE(wait([&] {return outputs.size() == frame && acks.size() == frame;}));
  }
  EXPECT_GT(classes.size(), 10u);
  EXPECT_LT(classes.size(), 40u);
  const auto right = std::count(classes.begin(), classes.end(), 6);
  EXPECT_GT(right, 0);
  EXPECT_LT(right, static_cast<int64_t>(classes.size()));
  EXPECT_TRUE(std::all_of(classes.begin(), classes.end(), [](int c) {return c >= 4 && c <= 7;}));
}

TEST_F(DetectorTest, DefeatStopsOnlyThatRobotsDetectionsEvenWithoutMoreTruth)
{
  auto referee = observer->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/sim/match/referee", rclcpp::QoS(1).reliable().transient_local());
  auto second = gz.Advertise<gz::msgs::Pose_V>("/model/opponent_1/pose");
  start(true, -1.0, true);
  time(0);
  ASSERT_TRUE(wait([this] {return ready == 1;}));
  ASSERT_TRUE(wait([&] {
    return ours.HasConnections() && theirs.HasConnections() && second.HasConnections() &&
           referee->get_subscription_count() == 1;
  }));
  pose(ours, "sentry", 0);
  pose(theirs, "opponent_0", 0, true);
  pose(second, "opponent_1", 0, true);
  pose(ours, "sentry", 34000000);
  pose(theirs, "opponent_0", 17000000, true);
  pose(second, "opponent_1", 34000000, true);
  time(17000000);
  ASSERT_TRUE(wait([this] {return outputs.size() == 1 && acks.size() == 1;}));
  EXPECT_EQ(classes, (std::vector<int32_t>{6, 7}));

  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp.nanosec = 34000000;
  auto & status = message.status.emplace_back();
  status.name = "opponent_0";
  status.message = "defeated";
  referee->publish(message);
  time(34000000);
  ASSERT_TRUE(wait([this] {return outputs.size() == 2 && acks.size() == 2;}));
  EXPECT_EQ(acks.back(), 34000000u);
  EXPECT_EQ(detection_counts.back(), 1u);
  EXPECT_EQ(classes, (std::vector<int32_t>{6, 7, 7}));
}

TEST_F(DetectorTest, DelayedStartAndLateReadySubscriber)
{
  start(true);
  std::this_thread::sleep_for(200ms);
  time(0);
  ASSERT_TRUE(wait([this] {return ready == 1;}));
  int late_ready = 0;
  auto late = observer->create_subscription<std_msgs::msg::Header>(
    "/detector_standin/ready", rclcpp::QoS(1).reliable().transient_local(),
    [&late_ready](std_msgs::msg::Header::ConstSharedPtr) {++late_ready;});
  ASSERT_TRUE(wait([&late_ready] {return late_ready == 1;}));
  ASSERT_TRUE(wait([this] {return ours.HasConnections() && theirs.HasConnections();}));
  pose(ours, "sentry", 0);
  pose(theirs, "opponent_0", 0);
  pose(ours, "sentry", 17000000);
  pose(theirs, "opponent_0", 17000000);
  time(17000000);
  ASSERT_TRUE(wait([this] {return !acks.empty() && !outputs.empty();}));
  EXPECT_EQ(acks.front(), 17000000u);
  EXPECT_EQ(outputs.front(), 17000000u);
  EXPECT_EQ(detection_counts.front(), 0u);
}

TEST_F(DetectorTest, MissedEpochDoesNotAcknowledge)
{
  start(true);
  time(1000000);
  EXPECT_FALSE(wait([this] {return ready != 0 || !acks.empty();}, 300ms));
  time(0);
  EXPECT_FALSE(wait([this] {return ready != 0 || !acks.empty();}, 300ms));
}

TEST_F(DetectorTest, OverflowDoesNotAcknowledgeLateTruth)
{
  start(true);
  time(0);
  ASSERT_TRUE(wait([this] {return ready == 1;}));
  time(200000000);
  EXPECT_FALSE(wait([this] {return !acks.empty();}, 200ms));
  ASSERT_TRUE(wait([this] {return ours.HasConnections() && theirs.HasConnections();}));
  pose(ours, "sentry", 0);
  pose(theirs, "opponent_0", 0);
  pose(ours, "sentry", 200000000);
  pose(theirs, "opponent_0", 200000000);
  EXPECT_FALSE(wait([this] {return !acks.empty() || !outputs.empty();}, 300ms));
}

TEST_F(DetectorTest, LegacyPublishesWithClockAndTruth)
{
  start(false);
  ASSERT_TRUE(wait([this] {return ours.HasConnections() && theirs.HasConnections();}));
  pose(ours, "sentry", 0);
  pose(theirs, "opponent_0", 0);
  pose(ours, "sentry", 20000000);
  pose(theirs, "opponent_0", 20000000);
  time(17000000);
  ASSERT_TRUE(wait([this] {return !outputs.empty();}));
  EXPECT_TRUE(acks.empty());
}
}  // namespace
