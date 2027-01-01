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
