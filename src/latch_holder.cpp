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

#include <memory>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

class LatchHolder final : public rclcpp::Node
{
public:
  LatchHolder()
  : Node("foxglove_latch_holder")
  {
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    tf_static_ = create_publisher<tf2_msgs::msg::TFMessage>("/tf_static", qos);
    map_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", qos);
    robot_description_ = create_publisher<std_msgs::msg::String>("/robot_description", qos);
  }

private:
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr robot_description_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LatchHolder>());
  rclcpp::shutdown();
  return 0;
}
