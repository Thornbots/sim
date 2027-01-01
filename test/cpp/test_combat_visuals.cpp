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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <map>
#include <mutex>
#include <utility>
#include <vector>

#include "gz/msgs/boolean.pb.h"
#include "gz/msgs/empty.pb.h"
#include "gz/msgs/marker_v.pb.h"
#include "gz/msgs/scene.pb.h"
#include "gz/msgs/visual.pb.h"
#include "gz/transport/Node.hh"

#include "sim/combat_visuals.hpp"

namespace
{
namespace visuals = sim::combat_visuals;

TEST(CombatVisuals, SamplesTheBallFromMuzzleUntilImpact)
{
  const Eigen::Vector3d muzzle(1.0, 2.0, 0.5);
  const auto trajectory = sim::combat::launch_trajectory(
    muzzle, Eigen::Vector3d::UnitX(), Eigen::Vector3d(-1.0, 2.0, 0.5));
  const visuals::Flight flight{trajectory, 2.0, 2.2, 2.1};

  EXPECT_FALSE(flight.position(1.999));
  ASSERT_TRUE(flight.position(2.0));
  EXPECT_TRUE(flight.position(2.0)->isApprox(muzzle));
  ASSERT_TRUE(flight.position(2.1));
  const Eigen::Vector3d expected(
    1.0 + 0.1 * (sim::combat::kMuzzleSpeed - 1.0), 2.2, 0.55 + 0.005 * sim::combat::kGravity);
  EXPECT_TRUE(flight.position(2.1)->isApprox(expected));
  ASSERT_TRUE(flight.position(2.15));
  EXPECT_TRUE(flight.position(2.15)->isApprox(expected));
  EXPECT_FALSE(flight.position(2.2));
}

TEST(CombatVisuals, BallIsASingleFluorescentSphereAtEveryDistance)
{
  const Eigen::Vector3d position(1.0, -2.0, 0.5);
  const auto near = visuals::ball_marker(7, position, position + Eigen::Vector3d::UnitX());
  const auto far = visuals::ball_marker(7, position, position + 10 * Eigen::Vector3d::UnitX());
  EXPECT_EQ(near.type(), gz::msgs::Marker::SPHERE);
  EXPECT_EQ(near.visibility(), gz::msgs::Marker::GUI);
  EXPECT_EQ(near.id(), far.id());
  EXPECT_EQ(far.point_size(), 0);
  EXPECT_GT(far.lifetime().nsec(), 0);
  EXPECT_DOUBLE_EQ(far.pose().position().x(), position.x());
  EXPECT_DOUBLE_EQ(far.pose().position().y(), position.y());
  EXPECT_DOUBLE_EQ(far.pose().position().z(), position.z());
  EXPECT_DOUBLE_EQ(near.scale().x(), 0.017);
  EXPECT_DOUBLE_EQ(far.scale().x(), 0.12);
  EXPECT_DOUBLE_EQ(far.scale().x(), far.scale().y());
  EXPECT_DOUBLE_EQ(far.scale().x(), far.scale().z());
  const auto & glow = far.material().emissive();
  EXPECT_GT(glow.g(), glow.r());
  EXPECT_GT(glow.r(), glow.b());
}

TEST(CombatVisuals, RepeatedHitsExtendOnlyTheHitPanelsBlink)
{
  visuals::PanelLight hit_panel, other_panel;
  hit_panel.hit(2.0);
  EXPECT_FALSE(hit_panel.dark(1.999, false));
  EXPECT_TRUE(hit_panel.dark(2.0, false));
  EXPECT_FALSE(other_panel.dark(2.0, false));
  EXPECT_TRUE(hit_panel.dark(2.149, false));
  EXPECT_FALSE(hit_panel.dark(2.150, false));
  hit_panel.hit(2.1);
  EXPECT_TRUE(hit_panel.dark(2.2, false));
  EXPECT_FALSE(hit_panel.dark(2.250, false));
  EXPECT_TRUE(hit_panel.dark(3.0, true));
  EXPECT_TRUE(other_panel.dark(3.0, true));
}
class CombatVisualTransport : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    ASSERT_EQ(setenv("GZ_PARTITION", "combat_visual_driver_unit", 1), 0);
  }

  void markers()
  {
    ASSERT_TRUE(node_.Advertise("/marker_array", &CombatVisualTransport::on_markers, this));
  }

  void armor()
  {
    ASSERT_TRUE(node_.Advertise("/world/field/scene/info", &CombatVisualTransport::scene, this));
    ASSERT_TRUE(node_.Advertise("/world/field/visual_config", &CombatVisualTransport::visual, this));
  }

  template<typename Predicate>
  bool wait(Predicate predicate, std::chrono::milliseconds timeout = std::chrono::seconds(3))
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, predicate);
  }

  std::atomic<double> time_{2.0};
  void block_scene(bool block)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    block_scene_ = block;
    cv_.notify_all();
  }

  double sampled_clock()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++clock_reads_;
    cv_.notify_all();
    return time_;
  }

  std::chrono::steady_clock::time_point sampled_wall_clock()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto sampled = std::chrono::steady_clock::time_point{} +
      std::chrono::milliseconds(wall_ms_.load());
    if (!first_add_ack_sampled_ && !commands_.empty() &&
      commands_.front().action() == gz::msgs::Marker::ADD_MODIFY)
    {
      first_add_ack_sampled_ = true;
      cv_.notify_all();
    }
    return sampled;
  }

  int clock_reads_ = 0;
  std::atomic<int> wall_ms_{0};
  bool first_add_ack_sampled_ = false;
  bool scene_waiting_ = false;
  bool reject_first_add_ = false;
  bool reject_first_clear_ = false;
  std::atomic<bool> reject_second_dim_{false};
  std::vector<gz::msgs::Marker> commands_;
  std::vector<std::pair<uint32_t, bool>> lamp_writes_;
  std::map<uint32_t, bool> dark_;

private:
  bool on_markers(const gz::msgs::Marker_V & request, gz::msgs::Boolean & reply)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    commands_.insert(commands_.end(), request.marker().begin(), request.marker().end());
    const auto action = request.marker(0).action();
    const bool reject =
      (action == gz::msgs::Marker::ADD_MODIFY && std::exchange(reject_first_add_, false)) ||
      (action == gz::msgs::Marker::DELETE_ALL && std::exchange(reject_first_clear_, false));
    reply.set_data(!reject);
    cv_.notify_all();
    return true;
  }

  bool scene(const gz::msgs::Empty &, gz::msgs::Scene & reply)
  {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      scene_waiting_ = true;
      cv_.notify_all();
      cv_.wait_for(lock, std::chrono::seconds(2), [this] {return !block_scene_;});
    }
    auto * model = reply.add_model();
    model->set_name("target");
    for (uint32_t panel = 0; panel < 4; ++panel) {
      auto * link = model->add_link();
      link->set_name("armor_" + std::to_string(panel));
      for (uint32_t lamp = 1; lamp <= 2; ++lamp) {
        auto * visual = link->add_visual();
        visual->set_id(panel * 2 + lamp);
        visual->mutable_material()->mutable_emissive()->set_r(1.F);
      }
    }
    return true;
  }

  bool visual(const gz::msgs::Visual & request, gz::msgs::Boolean & reply)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool dark = request.material().emissive().r() < .1F;
    dark_[request.id()] = dark;
    lamp_writes_.emplace_back(request.id(), dark);
    cv_.notify_all();
    reply.set_data(!(dark && request.id() == 2 && reject_second_dim_));
    return true;
  }

  std::mutex mutex_;
  std::condition_variable cv_;
  bool block_scene_ = false;
  gz::transport::Node node_;
};

TEST_F(CombatVisualTransport, LateGuiSkipsExpiredFlightsAndPausedUpdates)
{
  const sim::combat::Trajectory trajectory{Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()};
  visuals::Display display(true, false, [this] {return sampled_clock();});
  display.flight("source", {trajectory, 2.0, 2.1, 2.05});
  ASSERT_TRUE(wait([this] {return clock_reads_ >= 3;}));
  time_ = 2.2;
  markers();
  display.flight("source", {trajectory, 2.2, 2.4, 2.2});
  ASSERT_TRUE(wait([this] {return !commands_.empty();}));
  EXPECT_FALSE(wait([this] {return commands_.size() > 1;}, std::chrono::milliseconds(80)));
  EXPECT_EQ(commands_.front().action(), gz::msgs::Marker::ADD_MODIFY);
}

TEST_F(CombatVisualTransport, ShortFlightStillDrawsAfterItsImpact)
{
  markers();
  const sim::combat::Trajectory trajectory{Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()};
  using namespace std::chrono_literals;
  visuals::Display display(
    true, false, [this] {return time_.load();}, [this] {return sampled_wall_clock();});
  display.flight("source", {trajectory, 1.99, 1.995, 1.995});
  ASSERT_TRUE(wait([this] {return first_add_ack_sampled_;}));
  EXPECT_EQ(commands_.front().action(), gz::msgs::Marker::ADD_MODIFY);
  EXPECT_DOUBLE_EQ(commands_.front().pose().position().x(), 0.);
  wall_ms_ = 99;
  time_ = 2.07;
  ASSERT_TRUE(wait([this] {return commands_.size() == 2;}));
  EXPECT_EQ(commands_.back().action(), gz::msgs::Marker::ADD_MODIFY);
  EXPECT_FALSE(wait([this] {return commands_.size() > 2;}, 40ms));
  wall_ms_ = 100;
  ASSERT_TRUE(wait([this] {return commands_.size() == 3;}));
  EXPECT_EQ(commands_.back().action(), gz::msgs::Marker::DELETE_MARKER);
}

TEST_F(CombatVisualTransport, WallHoldStillWaitsForTheSimClock)
{
  markers();
  const sim::combat::Trajectory trajectory{Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()};
  using namespace std::chrono_literals;
  visuals::Display display(
    true, false, [this] {return time_.load();}, [this] {return sampled_wall_clock();});
  display.flight("source", {trajectory, 1.99, 1.995, 1.995});
  ASSERT_TRUE(wait([this] {return first_add_ack_sampled_;}));
  wall_ms_ = 110;
  EXPECT_FALSE(wait([this] {return commands_.size() > 1;}, 40ms));
  time_ = 2.05;
  ASSERT_TRUE(wait([this] {return commands_.size() == 2;}));
  EXPECT_EQ(commands_.back().action(), gz::msgs::Marker::DELETE_MARKER);
}

TEST_F(CombatVisualTransport, RejectedAddRetriesAtTheSameClockSample)
{
  reject_first_add_ = true;
  markers();
  const sim::combat::Trajectory trajectory{Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()};
  visuals::Display display(true, false, [this] {return time_.load();});
  display.flight("source", {trajectory, 2.0, 2.2, 2.0});
  ASSERT_TRUE(wait([this] {return commands_.size() >= 2;}));
  EXPECT_FALSE(wait([this] {return commands_.size() > 2;}, std::chrono::milliseconds(80)));
  EXPECT_EQ(commands_[0].SerializeAsString(), commands_[1].SerializeAsString());
}

TEST_F(CombatVisualTransport, PausedTeardownRetriesOnlyItsOwnNamespace)
{
  reject_first_clear_ = true;
  markers();
  const sim::combat::Trajectory trajectory{Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()};
  auto first = std::make_unique<visuals::Display>(true, false, [this] {return time_.load();});
  first->flight("source", {trajectory, 2.0, 2.2, 2.0});
  ASSERT_TRUE(wait([this] {return !commands_.empty();}));
  visuals::Display second(true, false, [this] {return time_.load();});
  second.flight("source", {trajectory, 2.0, 2.2, 2.0});
  ASSERT_TRUE(wait([this] {return commands_.size() >= 2;}));
  first.reset();
  ASSERT_TRUE(wait([this] {return commands_.size() >= 4;}));
  EXPECT_NE(commands_[0].ns(), commands_[1].ns());
  EXPECT_EQ(commands_[2].action(), gz::msgs::Marker::DELETE_ALL);
  EXPECT_EQ(commands_[2].ns(), commands_[0].ns());
  EXPECT_EQ(commands_[2].SerializeAsString(), commands_[3].SerializeAsString());
}

TEST_F(CombatVisualTransport, ClockResetClearsBallsAndRestoresArmor)
{
  markers();
  armor();
  const sim::combat::Trajectory trajectory{Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()};
  visuals::Display display(true, true, [this] {return time_.load();});
  display.flight("source", {trajectory, 2.0, 2.2, 2.1});
  display.hit("target", 0);
  ASSERT_TRUE(wait([this] {return !commands_.empty() && dark_[1] && dark_[2];}));
  time_ = 1.0;
  display.flight("source", {trajectory, 1.0, 1.2, 1.1});
  EXPECT_TRUE(wait([this] {
    return commands_.size() == 3 && !dark_[1] && !dark_[2];
  }));
  ASSERT_EQ(commands_.size(), 3u);
  EXPECT_EQ(commands_[1].action(), gz::msgs::Marker::DELETE_ALL);
  EXPECT_EQ(commands_[2].action(), gz::msgs::Marker::ADD_MODIFY);
  EXPECT_NE(commands_[0].id(), commands_[2].id());
}

TEST_F(CombatVisualTransport, SlowArmorDiscoveryDoesNotHoldProjectileUpdates)
{
  markers();
  armor();
  block_scene(true);
  visuals::Display display(true, true, [this] {return time_.load();});
  display.hit("target", 0);
  ASSERT_TRUE(wait([this] {return scene_waiting_;}));
  const sim::combat::Trajectory trajectory{Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()};
  display.flight("source", {trajectory, 2.0, 2.2, 2.1});
  const bool shown = wait([this] {return !commands_.empty();}, std::chrono::milliseconds(400));
  block_scene(false);
  EXPECT_TRUE(shown);
}

TEST_F(CombatVisualTransport, FailedDimRestoresTheWholePanelAndTeardownRelights)
{
  armor();
  auto display = std::make_unique<visuals::Display>(false, true, [this] {return time_.load();});
  reject_second_dim_ = true;
  display->hit("target", 0);
  ASSERT_TRUE(wait([this] {return lamp_writes_.size() >= 4 && !dark_[1] && !dark_[2];}));
  reject_second_dim_ = false;
  display->hit("target", 0);
  ASSERT_TRUE(wait([this] {return dark_[1] && dark_[2];}));
  display.reset();
  EXPECT_TRUE(wait([this] {return !dark_[1] && !dark_[2];}));
}

TEST_F(CombatVisualTransport, ShutdownFlushesDefeatAndKeepsAllPanelsDark)
{
  armor();
  {
    visuals::Display display(false, true, [this] {return time_.load();});
    display.defeat("target");
  }
  ASSERT_EQ(dark_.size(), 8u);
  for (const auto & lamp : dark_) {EXPECT_TRUE(lamp.second);}
}
}  // namespace
