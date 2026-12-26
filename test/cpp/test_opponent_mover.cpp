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

// OpponentMover's lockstep wait, driven step by step without a gz server.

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
  // Before the fixture's members: the mover's node reads it when constructed.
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
  // The newest sample the producer has made. As target_driver does while the clock stands
  // still, it is sent again, so discovery cannot lose it.
  void sample(int ms) {newest_ = ms;}
  // A path sample whose x is its own time, at rest.
  void publish(int ms)
  {
    gz::msgs::Odometry msg;
    msg.mutable_header()->mutable_stamp()->set_nsec(ms * 1000000);
    msg.mutable_pose()->mutable_position()->set_x(ms);
    msg.mutable_pose()->mutable_orientation()->set_w(1.0);
    path_.Publish(msg);
  }
  // The step that ends 1 ms after `before`; returns the x it commanded, or -1.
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
  // The server may run another step before it stops; that one must not wait or move.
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
