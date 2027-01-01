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

// Only AddressSanitizer (CMakeLists.txt) catches the failure this guards.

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
