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

// A release may still be in LockstepGate's callback while Gazebo destroys the gate.
// Built with AddressSanitizer, which sees a callback read freed members.

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>
#include <sdf/Root.hh>
#include <sdf/World.hh>

#include "../../src/lockstep_gate.cpp"

TEST(LockstepGateTeardown, ReleasesArrivingDuringDestructionAreHarmless)
{
  setenv("GZ_PARTITION", ("gate_teardown_" + std::to_string(getpid())).c_str(), 1);
  sdf::Root root;
  ASSERT_TRUE(root.LoadSdfString(
      "<sdf version='1.9'><world name='w'><plugin filename='lockstep_gate' "
      "name='sim::LockstepGate'/></world></sdf>").empty());
  std::atomic<bool> done{false};
  std::vector<std::thread> publishers;
  for (int i = 0; i < 4; ++i) {
    publishers.emplace_back([&done] {
        gz::transport::Node node;
        auto release = node.Advertise<gz::msgs::Time>("/sim/lockstep/release");
        gz::msgs::Time msg;
        for (int64_t step = 0; !done; ++step) {
          msg.set_nsec(step % 1000000000);
          release.Publish(msg);
        }
      });
  }
  for (int i = 0; i < 2000; ++i) {
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager events;
    auto gate = std::make_unique<sim::LockstepGate>();
    gate->Configure(
      gz::sim::kNullEntity, root.WorldByIndex(0)->Plugins().at(0).ToElement(), ecm, events);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    gate.reset();
  }
  done = true;
  for (auto & publisher : publishers) {publisher.join();}
}
