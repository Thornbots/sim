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

// Which robots the simulated lidar sees: README.md#which-robots-the-lidar-sees.

#include <gtest/gtest.h>
#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "sim/combat.hpp"
#include "sim/process.hpp"

namespace
{

const char kXacro[] = SIM_SOURCE_DIR "/urdf/sentry_v2.urdf.xacro";

std::string xacro(const std::vector<std::string> & args)
{
  std::vector<std::string> command{"xacro", kXacro};
  command.insert(command.end(), args.begin(), args.end());
  return sim::capture(command, 60.0);
}

void parse(tinyxml2::XMLDocument & doc, const std::vector<std::string> & args)
{
  if (doc.Parse(xacro(args).c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("xacro output is not XML");
  }
}

Eigen::Vector3d xyz(const tinyxml2::XMLElement * parent)
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  const auto * origin = parent->FirstChildElement("origin");
  if (origin && origin->Attribute("xyz")) {
    std::istringstream(origin->Attribute("xyz")) >> p.x() >> p.y() >> p.z();
  }
  return p;
}

// A link's origin in root with every joint at zero, up translation-only joints.
Eigen::Vector3d link_origin(const tinyxml2::XMLElement * robot, std::string link)
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  while (link != "root") {
    const auto * joint = robot->FirstChildElement("joint");
    while (joint && joint->FirstChildElement("child")->Attribute("link") != link) {
      joint = joint->NextSiblingElement("joint");
    }
    if (!joint) {throw std::runtime_error("no joint to " + link);}
    p += xyz(joint);
    link = joint->FirstChildElement("parent")->Attribute("link");
  }
  return p;
}

// Widest horizontal extent, over all view directions, of a link's CAD at height
// z in root; 0 when the plane misses it.
double section_width(const tinyxml2::XMLElement * robot, const std::string & name, double z)
{
  const auto * link = robot->FirstChildElement("link");
  while (link && name != link->Attribute("name")) {link = link->NextSiblingElement("link");}
  const Eigen::Vector3d base = link_origin(robot, name);
  std::vector<Eigen::Vector2d> cut;
  for (auto * visual = link->FirstChildElement("visual"); visual;
    visual = visual->NextSiblingElement("visual"))
  {
    const auto * mesh = visual->FirstChildElement("geometry")->FirstChildElement("mesh");
    if (!mesh) {continue;}
    const std::string file = mesh->Attribute("filename");
    const Eigen::Vector3d offset = base + xyz(visual);
    for (const auto & triangle : sim::combat::load_stl(
        std::string(SIM_SOURCE_DIR) + file.substr(file.find("/urdf/"))))
    {
      for (int i = 0; i < 3; ++i) {
        const Eigen::Vector3d a = triangle[i] + offset, b = triangle[(i + 1) % 3] + offset;
        if (std::min(a.z(), b.z()) <= z && z < std::max(a.z(), b.z())) {
          cut.push_back((a + (b - a) * (z - a.z()) / (b.z() - a.z())).head<2>());
        }
      }
    }
  }
  double widest = 0;
  for (int degree = 0; degree < 180 && !cut.empty(); degree += 5) {
    const Eigen::Vector2d axis(std::cos(degree * M_PI / 180), std::sin(degree * M_PI / 180));
    double low = std::numeric_limits<double>::infinity(), high = -low;
    for (const auto & p : cut) {
      low = std::min(low, axis.dot(p));
      high = std::max(high, axis.dot(p));
    }
    widest = std::max(widest, high - low);
  }
  return widest;
}

}  // namespace

TEST(LidarVisibility, OnlyOtherRobotsShareABitWithTheLidarMask)
{
  for (const std::string team : {"", "red", "blue"}) {
    for (const bool opponent : {false, true}) {
      std::vector<std::string> args{std::string("opponent:=") + (opponent ? "true" : "false")};
      if (!team.empty()) {args.push_back("team:=" + team);}
      tinyxml2::XMLDocument doc;
      parse(doc, args);
      int visuals = 0;
      for (auto * gazebo = doc.RootElement()->FirstChildElement("gazebo"); gazebo;
        gazebo = gazebo->NextSiblingElement("gazebo"))
      {
        const auto * visual = gazebo->FirstChildElement("visual");
        if (!visual) {continue;}
        ++visuals;
        const auto * flags = visual->FirstChildElement("visibility_flags");
        ASSERT_TRUE(flags) << gazebo->Attribute("reference");
        EXPECT_EQ((std::stoul(flags->GetText(), nullptr, 16) & 0x01u) != 0u, opponent)
          << gazebo->Attribute("reference") << " team " << team;
      }
      EXPECT_GT(visuals, 0);
    }
  }
}

// A CAD export that moves the lidar or the head could leave robots invisible.
TEST(LidarVisibility, TheScanPlaneCutsTheHeadAndClearsTheChassis)
{
  tinyxml2::XMLDocument doc;
  parse(doc, {});
  const auto * robot = doc.RootElement();
  const double z = link_origin(robot, "lidar").z();
  const double head = std::max(
    section_width(robot, "head", z), section_width(robot, "head_pitch", z));
  EXPECT_GT(head, 0.10);  // thornbots_pkg's lidar_tracker accepts 0.10-0.45 m
  EXPECT_LT(head, 0.45);
  EXPECT_EQ(section_width(robot, "root", z), 0.0);
}
