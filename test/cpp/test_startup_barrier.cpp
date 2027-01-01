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

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include "sim/discovery_drops.hpp"
#include "sim/process.hpp"

namespace
{
using namespace std::chrono_literals;
constexpr int kDomain = 84;  // not next to another test's: the last port borders the next domain

class FullSocket
{
public:
  explicit FullSocket(int offset = 10 + 2 * 119)
  {
    in_ = socket(AF_INET, SOCK_DGRAM, 0);
    out_ = socket(AF_INET, SOCK_DGRAM, 0);
    const int small = 2048;
    setsockopt(in_, SOL_SOCKET, SO_RCVBUF, &small, sizeof(small));
    at_.sin_family = AF_INET;
    at_.sin_port = htons(7400 + 250 * kDomain + offset);
    at_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bound = bind(in_, reinterpret_cast<sockaddr *>(&at_), sizeof(at_)) == 0;
  }
  ~FullSocket() {close(in_); close(out_);}
  void overflow()
  {
    const std::vector<char> packet(1000);
    for (int i = 0; i < 20; ++i) {
      sendto(out_, packet.data(), packet.size(), 0, reinterpret_cast<sockaddr *>(&at_),
        sizeof(at_));
    }
  }
  bool bound = false;

private:
  int in_, out_;
  sockaddr_in at_{};
};

TEST(DiscoveryDrops, CountsOnlyNewDropsOnThisDomainsDiscoverySockets)
{
  FullSocket discovery, user_data(11 + 2 * 119);
  ASSERT_TRUE(discovery.bound && user_data.bound);
  sim::DiscoveryDrops drops(kDomain), other(kDomain + 1);
  EXPECT_EQ(drops.poll(), 0u);
  user_data.overflow();
  EXPECT_EQ(drops.poll(), 0u);
  discovery.overflow();
  EXPECT_GT(drops.poll(), 0u);
  EXPECT_EQ(drops.poll(), 0u);
  EXPECT_EQ(other.poll(), 0u);
}

TEST(DiscoveryDrops, AnUnreadableTableIsAnErrorNotZeroDrops)
{
  sim::DiscoveryDrops drops(kDomain, "/nonexistent/udp");
  EXPECT_THROW(drops.poll(), std::runtime_error);
}

TEST(StartupBarrier, WaitsUntilDiscoveryStopsDroppingPackets)
{
  const std::string log = "/tmp/startup_barrier_" + std::to_string(getpid()) + ".log";
  auto node = std::make_shared<rclcpp::Node>("barrier_test_stack");
  bool ready = false;
  auto sub = node->create_subscription<std_msgs::msg::Header>(
    "/startup_barrier/ready", rclcpp::QoS(1).reliable().transient_local(),
    [&](std_msgs::msg::Header::ConstSharedPtr) {ready = true;});
  FullSocket socket;
  ASSERT_TRUE(socket.bound);
  bool losing = true;
  const auto wait = [&](const std::function<bool()> & done, std::chrono::duration<double> limit) {
      const auto end = std::chrono::steady_clock::now() + limit;
      while (!done() && std::chrono::steady_clock::now() < end) {
        if (losing) {socket.overflow();}
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(10ms);
      }
      return done();
    };
  sim::LaunchTree tree({STARTUP_BARRIER_EXE, "--ros-args", "-p", "nodes:=[barrier_test_stack]",
      "-p", "settle_s:=1.0"}, log);
  ASSERT_TRUE(wait([&] {return sub->get_publisher_count() > 0;}, 20s)) << tree.read_log();
  EXPECT_FALSE(wait([&] {return ready;}, 4s)) << "ready while discovery was losing packets";
  losing = false;
  const auto quiet = std::chrono::steady_clock::now();
  EXPECT_TRUE(wait([&] {return ready;}, 10s)) << tree.read_log();
  EXPECT_GT(std::chrono::steady_clock::now() - quiet, 900ms);
}
}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  setenv("ROS_DOMAIN_ID", std::to_string(kDomain).c_str(), 1);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
