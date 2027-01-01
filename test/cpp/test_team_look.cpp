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
#include <tinyxml2.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "sim/led_panel.hpp"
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

std::string print(const tinyxml2::XMLElement * element)
{
  tinyxml2::XMLPrinter printer;
  element->Accept(&printer);
  return printer.CStr();
}

struct Physics
{
  std::map<std::string, std::string> links, joints;
  std::vector<std::string> visual_only;
};

Physics physics(const std::string & urdf)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("xacro output is not XML");
  }
  Physics result;
  const auto * robot = doc.RootElement();
  for (auto * link = robot->FirstChildElement("link"); link;
    link = link->NextSiblingElement("link"))
  {
    std::string body;
    for (auto * child = link->FirstChildElement(); child; child = child->NextSiblingElement()) {
      if (std::string(child->Name()) != "visual") {body += print(child);}
    }
    if (body.empty() && link->FirstChildElement("visual")) {
      result.visual_only.push_back(link->Attribute("name"));
      continue;
    }
    result.links[link->Attribute("name")] = body;
  }
  for (auto * joint = robot->FirstChildElement("joint"); joint;
    joint = joint->NextSiblingElement("joint"))
  {
    result.joints[joint->Attribute("name")] = print(joint);
  }
  return result;
}

}  // namespace

TEST(TeamLook, AddsOnlyVisualOnlyLinksOnFixedJoints)
{
  for (const std::string opponent : {"false", "true"}) {
    const auto plain = physics(xacro({"opponent:=" + opponent}));
    for (const std::string team : {"red", "blue"}) {
      const auto dressed = physics(xacro({"opponent:=" + opponent, "team:=" + team}));
      EXPECT_EQ(dressed.links, plain.links) << team << " opponent " << opponent;
      // 4 LED faces, the indicator bar, 10 HP segments and 2 auxiliary lights
      EXPECT_EQ(dressed.visual_only.size(), plain.visual_only.size() + 17u);
      for (const auto & name : dressed.visual_only) {
        EXPECT_NE(name.rfind("armor_", 0), 0u) << name;
      }
      for (const auto & [name, joint] : dressed.joints) {
        if (plain.joints.count(name)) {
          EXPECT_EQ(joint, plain.joints.at(name)) << name;
        } else {
          EXPECT_NE(joint.find("type=\"fixed\""), std::string::npos) << name;
        }
      }
    }
  }
}

TEST(TeamLook, ArmorFacesShowTheNumberInTheTeamColour)
{
  const auto red = xacro({"team:=red"});
  EXPECT_NE(red.find("textures/armor_face_red_sentry.png"), std::string::npos);
  EXPECT_NE(xacro({"team:=red", "role:=standard"}).find("textures/armor_face_red_standard.png"),
    std::string::npos);
  EXPECT_THROW(xacro({"team:=red", "role:=hero"}), std::runtime_error);
  EXPECT_NE(red.find("0.92 0.16 0.16"), std::string::npos);
  EXPECT_EQ(red.find("0.16 0.47 1.0"), std::string::npos);
  const auto blue = xacro({"team:=blue"});
  EXPECT_NE(blue.find("textures/armor_face_blue_sentry.png"), std::string::npos);
  EXPECT_EQ(blue.find("armor_face_red"), std::string::npos);
  EXPECT_NE(blue.find("0.16 0.47 1.0"), std::string::npos);
  EXPECT_EQ(blue.find("0.92 0.16 0.16"), std::string::npos);
  EXPECT_EQ(xacro({}).find("armor_face"), std::string::npos);
  EXPECT_THROW(xacro({"team:=green"}), std::runtime_error);
}

TEST(TeamLook, ArmorFaceTexturesAreBuilt)
{
  for (const std::string role : {"red_sentry", "red_standard", "blue_sentry", "blue_standard"}) {
    std::ifstream png(std::string(SIM_TEXTURE_DIR) + "/armor_face_" + role + ".png",
      std::ios::binary);
    std::string header(24, '\0');
    ASSERT_TRUE(png.read(header.data(), 24)) << role;
    EXPECT_EQ(header.substr(1, 3), "PNG");
    const auto be32 = [&](size_t at) {
        return (static_cast<unsigned>(static_cast<unsigned char>(header[at])) << 24) |
               (static_cast<unsigned>(static_cast<unsigned char>(header[at + 1])) << 16) |
               (static_cast<unsigned>(static_cast<unsigned char>(header[at + 2])) << 8) |
               static_cast<unsigned>(static_cast<unsigned char>(header[at + 3]));
      };
    EXPECT_EQ(be32(16), 461u);
    EXPECT_EQ(be32(20), 401u);
  }
}

TEST(TeamLook, LightIndicatorIsFixedToTheRearChassis)
{
  tinyxml2::XMLDocument doc;
  ASSERT_EQ(doc.Parse(xacro({"team:=blue"}).c_str()), tinyxml2::XML_SUCCESS);
  int lights = 0;
  for (auto * joint = doc.RootElement()->FirstChildElement("joint"); joint;
    joint = joint->NextSiblingElement("joint"))
  {
    const std::string name = joint->Attribute("name");
    if (name.rfind("light_indicator", 0) != 0) {continue;}
    ++lights;
    EXPECT_STREQ(joint->Attribute("type"), "fixed") << name;
    const std::string parent = joint->FirstChildElement("parent")->Attribute("link");
    if (name == "light_indicator_link") {
      EXPECT_EQ(parent, "root");
      const auto * origin = joint->FirstChildElement("origin");
      ASSERT_NE(origin, nullptr);
      std::istringstream pose(origin->Attribute("xyz"));
      double x, y, z;
      ASSERT_TRUE(static_cast<bool>(pose >> x >> y >> z));
      EXPECT_LT(x, 0.0);
      EXPECT_LT(y, 0.0);
      EXPECT_GT(z, 0.0);
    } else {
      EXPECT_EQ(parent, "light_indicator") << name;
    }
  }
  EXPECT_EQ(lights, 13);
}

TEST(TeamLook, ArmorFaceTextureRejectsANumberWithoutAPattern)
{
  const std::string out = "/tmp/test_armor_face_2.png";
  std::remove(out.c_str());
  const std::string command = std::string(SIM_ARMOR_FACE_TEXTURE) + " red 2 " + out + " 2>/dev/null";
  EXPECT_NE(std::system(command.c_str()), 0);
  EXPECT_FALSE(std::ifstream(out).good());
}

TEST(LedPanel, TheKeypointLedsMatchTheModel)
{
  namespace led = sim::led_panel;
  const auto top_left = led::position(0, 1), bottom_right = led::position(17, 14);
  EXPECT_NEAR(bottom_right.x_mm - top_left.x_mm, 109.31, 1e-9);
  EXPECT_NEAR(top_left.y_mm - bottom_right.y_mm, 83.59, 1e-9);
}

TEST(LedPanel, LitCountsPerNumber)
{
  namespace led = sim::led_panel;
  for (const auto & [number, count] : std::map<char, int>{{'1', 108}, {'3', 118}, {'4', 124}, {'7', 115}}) {
    int lit = 0;
    for (int row = 0; row < led::kRows; ++row) {
      for (int col = 0; col < led::kCols; ++col) {lit += led::lit(led::pattern(number), col, row);}
    }
    EXPECT_EQ(lit, count) << number;
  }
  EXPECT_THROW(led::pattern('2'), std::invalid_argument);
}
