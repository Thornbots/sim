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

#include "sim/field_clearance.hpp"

#include "sim/combat.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>
#include <tinyxml2.h>
#include <utility>
#include <yaml-cpp/yaml.h>

namespace sim::field
{
using Point = Eigen::Vector2d;

double point_segment(const Point & p, const Point & a, const Point & b)
{
  const Point ab = b - a;
  const double n = ab.squaredNorm();
  const double s = n > 0 ? std::clamp((p - a).dot(ab) / n, 0.0, 1.0) : 0.0;
  return (p - a - s * ab).norm();
}

namespace
{

double cross(const Point & a, const Point & b) {return a.x() * b.y() - a.y() * b.x();}

std::vector<Point> convex_hull(std::vector<Point> p)
{
  std::sort(p.begin(), p.end(), [](const Point & a, const Point & b) {
      return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
  std::vector<Point> h(2 * p.size());
  size_t k = 0;
  for (size_t i = 0; i < p.size(); h[k++] = p[i++]) {
    while (k >= 2 && cross(h[k - 1] - h[k - 2], p[i] - h[k - 2]) <= 0) {--k;}
  }
  for (size_t i = p.size() - 1, t = k + 1; i > 0; h[k++] = p[--i]) {
    while (k >= t && cross(h[k - 1] - h[k - 2], p[i - 1] - h[k - 2]) <= 0) {--k;}
  }
  h.resize(k - 1);
  return h;
}

bool segments_cross(const Point & a, const Point & b, const Point & c, const Point & d)
{
  return cross(b - a, c - a) * cross(b - a, d - a) < 0 &&
         cross(d - c, a - c) * cross(d - c, b - c) < 0;
}

// Distance from a CCW convex footprint to one projected field triangle; 0 when they overlap.
double footprint_distance(const std::vector<Point> & hull, const std::array<Point, 3> & tri)
{
  double best = INFINITY;
  for (const auto & v : tri) {
    bool inside = true;
    for (size_t i = 0; i < hull.size(); ++i) {
      const Point & a = hull[i];
      const Point & b = hull[(i + 1) % hull.size()];
      inside = inside && cross(b - a, v - a) >= 0;
      best = std::min(best, point_segment(v, a, b));
    }
    if (inside) {return 0;}
  }
  const double area = cross(tri[1] - tri[0], tri[2] - tri[0]);
  for (const auto & v : hull) {
    bool inside = std::abs(area) > 1e-9;
    for (int i = 0; i < 3; ++i) {
      inside = inside && cross(tri[(i + 1) % 3] - tri[i], v - tri[i]) * area >= 0;
      best = std::min(best, point_segment(v, tri[i], tri[(i + 1) % 3]));
    }
    if (inside) {return 0;}
  }
  for (size_t i = 0; i < hull.size(); ++i) {
    for (int j = 0; j < 3; ++j) {
      if (segments_cross(hull[i], hull[(i + 1) % hull.size()], tri[j], tri[(j + 1) % 3])) {
        return 0;
      }
    }
  }
  return best;
}

// The gimbal's collision meshes stay inside this disc about the yaw axis at any yaw and
// pitch; its top is the raised pitch link's (0.561 above root) plus the root's height.
constexpr double kHeadRadius = 0.265, kTop = 0.60;

// Collision points of the gz model in root: wheels and chassis at zero joints, gimbal disc.
std::vector<Eigen::Vector3d> load_footprint(const std::string & share)
{
  tinyxml2::XMLDocument doc;
  const auto path = share + "/urdf/sentry_v2/sentry_v2.urdf";
  if (doc.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("cannot read " + path);
  }
  const auto origin = [](const tinyxml2::XMLElement * element) {
      Eigen::Vector3d xyz = Eigen::Vector3d::Zero(), rpy = Eigen::Vector3d::Zero();
      if (const auto * o = element->FirstChildElement("origin")) {
        if (const char * s = o->Attribute("xyz")) {
          std::istringstream(s) >> xyz.x() >> xyz.y() >> xyz.z();
        }
        if (const char * s = o->Attribute("rpy")) {
          std::istringstream(s) >> rpy.x() >> rpy.y() >> rpy.z();
        }
      }
      return sim::combat::armor_offset(xyz, rpy);
    };
  std::map<std::string, std::pair<std::string, Eigen::Matrix4d>> parents;
  for (auto * j = doc.RootElement()->FirstChildElement("joint"); j;
    j = j->NextSiblingElement("joint"))
  {
    parents[j->FirstChildElement("child")->Attribute("link")] =
    {j->FirstChildElement("parent")->Attribute("link"), origin(j)};
  }
  std::vector<Eigen::Vector3d> out;
  for (int i = 0; i < 48; ++i) {
    out.push_back(
      {kHeadRadius * std::cos(i * M_PI / 24), kHeadRadius * std::sin(i * M_PI / 24), 0.4});
  }
  for (auto * link = doc.RootElement()->FirstChildElement("link"); link;
    link = link->NextSiblingElement("link"))
  {
    for (auto * c = link->FirstChildElement("collision"); c;
      c = c->NextSiblingElement("collision"))
    {
      const auto * geometry = c->FirstChildElement("geometry");
      std::vector<Eigen::Vector3d> points;
      if (const auto * mesh = geometry->FirstChildElement("mesh")) {
        const std::string uri = mesh->Attribute("filename");
        for (const auto & triangle :
          sim::combat::load_stl(share + uri.substr(std::string("package://sim").size())))
        {
          points.insert(points.end(), triangle.begin(), triangle.end());
        }
      } else if (const auto * sphere = geometry->FirstChildElement("sphere")) {
        const double r = sphere->DoubleAttribute("radius");
        for (int i = 0; i < 24; ++i) {
          points.push_back({r * std::cos(i * M_PI / 12), r * std::sin(i * M_PI / 12), 0});
        }
      } else if (const auto * box = geometry->FirstChildElement("box")) {
        Eigen::Vector3d size;
        std::istringstream(box->Attribute("size")) >> size.x() >> size.y() >> size.z();
        for (int i = 0; i < 8; ++i) {
          points.push_back(Eigen::Vector3d(i & 1 ? .5 : -.5, i & 2 ? .5 : -.5, i & 4 ? .5 : -.5)
            .cwiseProduct(size));
        }
      }
      std::string name = link->Attribute("name");
      if (name == "head" || name == "head_pitch") {continue;}
      Eigen::Matrix4d to_root = origin(c);
      for (; parents.count(name); name = parents.at(name).first) {
        to_root = parents.at(name).second * to_root;
      }
      for (const auto & p : points) {
        out.push_back((to_root * p.homogeneous()).head<3>());
      }
    }
  }
  return out;
}
}  // namespace

ClearanceMap::ClearanceMap(const std::string & share)
: footprint_(load_footprint(share))
{
  for (const auto & t : sim::combat::load_field(share)) {
    const double low = std::min({t[0].z(), t[1].z(), t[2].z()});
    const double high = std::max({t[0].z(), t[1].z(), t[2].z()});
    // Anything taller than a floor seam and lower than the robot's top can be hit.
    if (high > 0.06 && low < kTop) {
      walls_.push_back({t[0].head<2>(), t[1].head<2>(), t[2].head<2>()});
    }
  }
  if (walls_.empty()) {throw std::runtime_error("field has no walls");}
}

void ClearanceMap::add_planning_map(const std::string & file, const std::string & team)
{
  int discs = 0;
  for (const auto & shape : YAML::LoadFile(file)["added"]) {
    const auto blocks = shape["blocks"].as<std::string>();
    if (shape["disc"]) {
      // A wall like any other, though gz lets the robot through.
      const auto d = shape["disc"].as<std::vector<double>>();
      const Point centre(d[0], d[1]);
      const auto rim = [&](int i) -> Point {
          return centre + d[2] * Point(std::cos(i * M_PI / 12), std::sin(i * M_PI / 12));
        };
      for (int i = 0; i < 24; ++i) {walls_.push_back({centre, rim(i), rim(i + 1)});}
      ++discs;
    }
    if (!shape["rectangle"] || (blocks != "both" && blocks != team)) {continue;}
    const auto r = shape["rectangle"].as<std::vector<double>>();
    const Point a(r[0], r[1]), b(r[2], r[1]), c(r[2], r[3]), d(r[0], r[3]);
    zones_.push_back({a, b, c});
    zones_.push_back({a, c, d});
  }
  if (zones_.empty() || discs != 1) {
    throw std::runtime_error(file + " needs zones and one bucket");
  }
}

std::vector<Point> ClearanceMap::hull(const Eigen::Matrix4d & root) const
{
  std::vector<Point> points;
  for (const auto & p : footprint_) {
    points.push_back((root * p.homogeneous()).head<2>());
  }
  return convex_hull(points);
}

bool ClearanceMap::in_zone(const Eigen::Matrix4d & root) const
{
  const auto footprint = hull(root);
  return std::any_of(
    zones_.begin(), zones_.end(),
    [&](const auto & zone) {return footprint_distance(footprint, zone) <= 0;});
}

Clearance ClearanceMap::clearance(const Eigen::Matrix4d & root) const
{
  const auto footprint = hull(root);
  const Point centre = root.block<2, 1>(0, 3);
  Clearance out;
  for (const auto & wall : walls_) {
    // Skip walls whose bounding box is more than 1.5 m from the chassis centre.
    bool far = false;
    for (int axis = 0; axis < 2; ++axis) {
      far = far ||
        std::min({wall[0][axis], wall[1][axis], wall[2][axis]}) > centre[axis] + 1.5 ||
        std::max({wall[0][axis], wall[1][axis], wall[2][axis]}) < centre[axis] - 1.5;
    }
    if (far) {continue;}
    const double d = footprint_distance(footprint, wall);
    if (d < out.distance) {
      out.distance = d;
      out.wall = (wall[0] + wall[1] + wall[2]) / 3;
    }
  }
  return out;
}
}  // namespace sim::field
