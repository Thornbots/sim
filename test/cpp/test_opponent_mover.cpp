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

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

#include <unistd.h>

#include <gtest/gtest.h>
#include <gz/msgs/time.pb.h>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

#include "../../src/opponent_mover.cpp"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class OpponentMoverTest : public ::testing::Test
{
protected:
  // The mover's node reads it when constructed, before SetUp.
  static void SetUpTestSuite()
  {
    setenv("GZ_PARTITION", ("mover_" + std::to_string(getpid())).c_str(), 1);
  }
  void SetUp() override
  {
    gz_ = std::make_unique<gz::transport::Node>();
    path_ = gz_->Advertise<gz::msgs::Odometry>("/model/opponent_0/path");
    gz_->Subscribe<gz::msgs::Time>(
      "/sim/lockstep/timeout", [this](const gz::msgs::Time &) {++timeouts_;});
    resend_ = std::thread([this] {
        for (; !done_; std::this_thread::sleep_for(20ms)) {
          if (newest_ > 0) {publish(newest_);}
        }
      });
    stopped_ = events_.Connect<gz::sim::events::Stop>([this] {stop_seen_ = true;});
  }
  void configure(const std::string & extra)
  {
    sdf::Root root;
    const auto errors = root.LoadSdfString(
      "<sdf version='1.9'><world name='w'><plugin filename='opponent_mover' "
      "name='sim::OpponentMover'><path_hz>100</path_hz>" + extra + "</plugin></world></sdf>");
    ASSERT_TRUE(errors.empty());
    model_ = ecm_.CreateEntity();
    ecm_.CreateComponent(model_, gz::sim::components::Model());
    ecm_.CreateComponent(model_, gz::sim::components::Name("opponent_0"));
    mover_.Configure(model_, root.WorldByIndex(0)->Plugins().at(0).ToElement(), ecm_, events_);
  }
  void TearDown() override
  {
    done_ = true;
    resend_.join();
  }
  void sample(int ms) {newest_ = ms;}
  void publish(int ms)
  {
    gz::msgs::Odometry msg;
    msg.mutable_header()->mutable_stamp()->set_nsec(ms * 1000000);
    msg.mutable_pose()->mutable_position()->set_x(ms);
    msg.mutable_pose()->mutable_orientation()->set_w(1.0);
    path_.Publish(msg);
  }
  double step_after(int before)
  {
    ecm_.RemoveComponent<gz::sim::components::WorldPoseCmd>(model_);
    gz::sim::UpdateInfo info;
    info.paused = false;
    info.dt = 1ms;
    info.simTime = std::chrono::milliseconds(before + 1);
    mover_.PreUpdate(info, ecm_);
    const auto * pose = ecm_.Component<gz::sim::components::WorldPoseCmd>(model_);
    return pose ? pose->Data().Pos().X() : -1.0;
  }

  std::unique_ptr<gz::transport::Node> gz_;
  gz::transport::Node::Publisher path_;
  std::atomic<int> timeouts_{0}, newest_{0};
  std::atomic<bool> done_{false};
  std::thread resend_;
  std::atomic<bool> stop_seen_{false};
  gz::sim::EntityComponentManager ecm_;
  gz::sim::EventManager events_;
  gz::common::ConnectionPtr stopped_;
  gz::sim::Entity model_ = gz::sim::kNullEntity;
  sim::OpponentMover mover_;
};

TEST_F(OpponentMoverTest, AMissingSampleStopsTheRunInsteadOfReusingTheLastOne)
{
  configure("<max_wait_s>1</max_wait_s>");
  sample(10);
  ASSERT_EQ(step_after(10), 10.0);
  EXPECT_EQ(step_after(20), -1.0) << "moved on a substitute sample";
  EXPECT_TRUE(stop_seen_);
  for (int i = 0; i < 100 && timeouts_ == 0; ++i) {std::this_thread::sleep_for(10ms);}
  EXPECT_EQ(timeouts_, 1);
  EXPECT_EQ(step_after(21), -1.0);
}

TEST_F(OpponentMoverTest, AMissingFirstSampleStopsTheRun)
{
  configure("<max_wait_s>1</max_wait_s>");
  EXPECT_EQ(step_after(10), -1.0);
  EXPECT_TRUE(stop_seen_);
}

TEST_F(OpponentMoverTest, ASampleSixSecondsLateOnlySlowsTheRun)
{
  configure("");
  sample(10);
  ASSERT_EQ(step_after(10), 10.0);
  std::thread late([this] {std::this_thread::sleep_for(6s); sample(20);});
  EXPECT_EQ(step_after(20), 20.0);
  late.join();
  EXPECT_FALSE(stop_seen_);
  EXPECT_EQ(timeouts_, 0);
}

TEST_F(OpponentMoverTest, AStopRequestEndsTheWaitWithoutATimeout)
{
  configure("");
  sample(10);
  ASSERT_EQ(step_after(10), 10.0);
  std::thread stop([this] {
      std::this_thread::sleep_for(200ms);
      events_.Emit<gz::sim::events::Stop>();
    });
  const auto start = Clock::now();
  EXPECT_EQ(step_after(20), -1.0);
  stop.join();
  EXPECT_LT(Clock::now() - start, 5s);
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(timeouts_, 0);
}
}  // namespace
