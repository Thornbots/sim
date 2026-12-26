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

// Destroys OpponentMover while paths keep arriving. Built with AddressSanitizer:
// a callback still running after the sample map is gone reads its freed nodes.

#include <atomic>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

#include "../../src/opponent_mover.cpp"

TEST(OpponentMoverTeardown, PathsArrivingDuringDestructionAreHarmless)
{
  setenv("GZ_PARTITION", ("mover_teardown_" + std::to_string(getpid())).c_str(), 1);
  sdf::Root root;
  ASSERT_TRUE(root.LoadSdfString(
      "<sdf version='1.9'><world name='w'><plugin filename='opponent_mover' "
      "name='sim::OpponentMover'/></world></sdf>").empty());
  std::atomic<bool> done{false};
  std::vector<std::thread> publishers;
  for (int i = 0; i < 4; ++i) {
    publishers.emplace_back([&done, i] {
        gz::transport::Node node;
        auto path = node.Advertise<gz::msgs::Odometry>("/model/opponent_0/path");
        gz::msgs::Odometry msg;
        for (int64_t stamp = i; !done; stamp += 4) {
          msg.mutable_header()->mutable_stamp()->set_nsec(stamp % 1000000000);
          path.Publish(msg);
        }
      });
  }
  for (int i = 0; i < 2000; ++i) {
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager events;
    const auto model = ecm.CreateEntity();
    ecm.CreateComponent(model, gz::sim::components::Model());
    ecm.CreateComponent(model, gz::sim::components::Name("opponent_0"));
    auto mover = std::make_unique<sim::OpponentMover>();
    mover->Configure(model, root.WorldByIndex(0)->Plugins().at(0).ToElement(), ecm, events);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    mover.reset();
  }
  done = true;
  for (auto & publisher : publishers) {publisher.join();}
}
