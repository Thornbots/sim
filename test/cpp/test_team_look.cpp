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

// The team look (sentry_v2.urdf.xacro team:=) changes visuals only.

#include <gtest/gtest.h>
#include <tinyxml2.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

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

// Every link's inertial and collisions and every joint, printed; and the
// visual-only links' names.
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
      // 8 armor light strips; the Light Indicator bar, 10 HP segments, 2 auxiliary lights.
      EXPECT_EQ(dressed.visual_only.size(), plain.visual_only.size() + 21u);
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

TEST(TeamLook, ArmorFacesShowTheStickerAndLightsShowTheTeam)
{
  const auto red = xacro({"team:=red"});
  EXPECT_NE(red.find("textures/armor_face_sentry.png"), std::string::npos);
  EXPECT_NE(xacro({"team:=red", "role:=standard"}).find("textures/armor_face_standard.png"),
    std::string::npos);
  EXPECT_THROW(xacro({"team:=red", "role:=hero"}), std::runtime_error);
  EXPECT_NE(red.find("0.92 0.16 0.16"), std::string::npos);
  EXPECT_EQ(red.find("0.16 0.47 1.0"), std::string::npos);  // no blue on a red robot
  const auto blue = xacro({"team:=blue"});
  EXPECT_NE(blue.find("0.16 0.47 1.0"), std::string::npos);
  EXPECT_EQ(blue.find("0.92 0.16 0.16"), std::string::npos);
  EXPECT_EQ(xacro({}).find("armor_face"), std::string::npos);  // untouched without a team
  EXPECT_THROW(xacro({"team:=green"}), std::runtime_error);
}

TEST(TeamLook, ArmorFaceTexturesAreBuilt)
{
  // From each role's sticker in urdf/sentry_v2/textures, else its number: 270 x 250 px.
  for (const std::string role : {"sentry", "standard"}) {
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
    EXPECT_EQ(be32(16), 270u);
    EXPECT_EQ(be32(20), 250u);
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
  EXPECT_EQ(lights, 13);  // bar, 10 HP segments, 2 auxiliary lights
}

TEST(TeamLook, ArmorFaceTextureFallsBackToDigitWhenIconIsMissing)
{
  const std::string out = "/tmp/test_armor_face_fallback.png";
  std::remove(out.c_str());
  const std::string log = sim::capture(
    {SIM_ARMOR_FACE_TEXTURE, "/nonexistent/armor_icon.png", "7", out}, 30.0);
  EXPECT_NE(log.find("drawing robot number 7"), std::string::npos);
  std::ifstream png(out, std::ios::binary);
  std::string header(24, '\0');
  ASSERT_TRUE(png.read(header.data(), 24));
  std::remove(out.c_str());
  EXPECT_EQ(header.substr(1, 3), "PNG");
  const auto be32 = [&](size_t at) {
      return (static_cast<unsigned>(static_cast<unsigned char>(header[at])) << 24) |
             (static_cast<unsigned>(static_cast<unsigned char>(header[at + 1])) << 16) |
             (static_cast<unsigned>(static_cast<unsigned char>(header[at + 2])) << 8) |
             static_cast<unsigned>(static_cast<unsigned char>(header[at + 3]));
    };
  EXPECT_EQ(be32(16), 270u);
  EXPECT_EQ(be32(20), 250u);
}
