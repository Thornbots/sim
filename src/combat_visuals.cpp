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

#include "sim/combat_visuals.hpp"

#include <array>
#include <chrono>
#include <condition_variable>
#include <map>
#include <mutex>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "gz/msgs/boolean.pb.h"
#include "gz/msgs/empty.pb.h"
#include "gz/msgs/marker_v.pb.h"
#include "gz/msgs/pose.pb.h"
#include "gz/msgs/scene.pb.h"
#include "gz/msgs/visual.pb.h"
#include "gz/transport/Node.hh"
#include "sim/field.hpp"

namespace sim::combat_visuals
{
namespace
{
using WallClock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using ShotKey = std::pair<std::string, double>;
constexpr char kBallNamespace[] = "combat_projectiles";
constexpr int kPanelCount = 4;

void colour(gz::msgs::Color * value, float r, float g, float b)
{
  value->set_r(r);
  value->set_g(g);
  value->set_b(b);
  value->set_a(1.0);
}

gz::msgs::Marker marker_command(uint64_t id, gz::msgs::Marker::Action action)
{
  gz::msgs::Marker marker;
  marker.set_ns(kBallNamespace);
  marker.set_id(id);
  marker.set_action(action);
  return marker;
}

std::optional<int> panel_index(std::string_view name, std::string_view prefix)
{
  const auto at = name.find(prefix);
  if (at == std::string_view::npos) {return std::nullopt;}
  const auto index = at + prefix.size();
  if (index < name.size() && name[index] >= '0' && name[index] < '0' + kPanelCount &&
    (index + 1 == name.size() || name[index + 1] == '_'))
  {
    return name[index] - '0';
  }
  return std::nullopt;
}

std::optional<int> panel_index(const gz::msgs::Link & link, const gz::msgs::Visual & visual)
{
  // Fixed-joint reduction can put the strip's original name inside an armor visual name.
  for (const auto prefix : {"light_strip_", "armor_"}) {
    if (const auto index = panel_index(visual.name(), prefix)) {return index;}
    if (const auto index = panel_index(link.name(), prefix)) {return index;}
  }
  return std::nullopt;
}

struct Hit
{
  std::string robot;
  int panel;
  double impact;
  bool defeated;
};

struct Lamp
{
  uint32_t id;
  gz::msgs::Material material;
  bool emissive;
  std::optional<bool> dark = false;
};

struct Armor
{
  std::array<PanelLight, kPanelCount> lights;
  std::array<std::vector<Lamp>, kPanelCount> lamps;
  std::optional<double> defeat;
  bool found = false;
};
}  // namespace

gz::msgs::Marker ball_marker(
  uint64_t id, const Eigen::Vector3d & position, const Eigen::Vector3d & eye)
{
  constexpr double kBallDiameter = 0.017;
  constexpr double kMinAngularDiameter = 0.012;
  const double diameter = std::max(kBallDiameter, kMinAngularDiameter * (position - eye).norm());
  auto marker = marker_command(id, gz::msgs::Marker::ADD_MODIFY);
  marker.set_type(gz::msgs::Marker::SPHERE);
  marker.set_visibility(gz::msgs::Marker::GUI);
  auto * pose = marker.mutable_pose();
  pose->mutable_orientation()->set_w(1.0);
  pose->mutable_position()->set_x(position.x());
  pose->mutable_position()->set_y(position.y());
  pose->mutable_position()->set_z(position.z());
  auto * scale = marker.mutable_scale();
  scale->set_x(diameter);
  scale->set_y(diameter);
  scale->set_z(diameter);
  auto * material = marker.mutable_material();
  colour(material->mutable_ambient(), 0.F, 0.F, 0.F);
  colour(material->mutable_diffuse(), 0.8F, 1.F, 0.02F);
  colour(material->mutable_emissive(), 0.8F, 1.F, 0.02F);
  return marker;
}

class Display::Worker
{
public:
  Worker(bool balls, bool blinks, std::function<double()> clock)
  : balls(balls), blinks(blinks), clock_(std::move(clock))
  {
    if (balls) {
      gz_.Subscribe<gz::msgs::Pose>("/gui/camera/pose", [this](const gz::msgs::Pose & pose) {
        const auto & p = pose.position();
        const Eigen::Vector3d eye(p.x(), p.y(), p.z());
        if (!eye.allFinite()) {return;}
        std::lock_guard<std::mutex> lock(mutex_);
        eye_ = eye;
      });
    }
    thread_ = std::thread([this] {run();});
  }

  ~Worker()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    cv_.notify_one();
    thread_.join();
    if (balls) {
      gz_.Request("/marker", marker_command(0, gz::msgs::Marker::DELETE_ALL));
      gz_.Unsubscribe("/gui/camera/pose");
    }
  }

  void flight(const std::string & shooter, const Flight & flight)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    flights_in_.insert_or_assign({shooter, flight.launch}, flight);
  }

  void hit(Hit hit)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    hits_in_.push_back(std::move(hit));
  }

  const bool balls, blinks;

private:
  void run()
  {
    for (;;) {
      std::map<ShotKey, Flight> flights;
      std::vector<Hit> hits;
      std::optional<Eigen::Vector3d> eye;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        if (cv_.wait_for(lock, 16ms, [this] {return stop_;})) {return;}
        flights.swap(flights_in_);
        hits.swap(hits_in_);
        eye = eye_;
      }
      for (const auto & [key, flight] : flights) {
        auto [it, inserted] = balls_.try_emplace(key, Ball{flight, next_id_, false});
        if (inserted) {++next_id_;}
        it->second.flight = flight;
      }
      for (const auto & hit : hits) {
        auto & armor = armors_[hit.robot];
        if (hit.defeated) {armor.defeat = hit.impact;}
        pending_hits_.push_back(hit);
      }
      const double time = clock_() - kDisplayDelaySeconds;
      draw(time, eye);
      update_armor(time);
    }
  }

  void draw(double time, const std::optional<Eigen::Vector3d> & eye)
  {
    gz::msgs::Marker_V commands;
    for (auto it = balls_.begin(); it != balls_.end();) {
      auto & ball = it->second;
      if (time >= ball.flight.end) {
        if (ball.shown) {
          *commands.add_marker() = marker_command(ball.id, gz::msgs::Marker::DELETE_MARKER);
        }
        it = balls_.erase(it);
        continue;
      }
      if (const auto position = ball.flight.position(time)) {
        const Eigen::Vector3d camera = eye.value_or(*position + Eigen::Vector3d(0., 0., 8.));
        *commands.add_marker() = ball_marker(ball.id, *position, camera);
        ball.shown = true;
      }
      ++it;
    }
    if (commands.marker_size()) {
      // MarkerManager exposes a two-way service.
      std::function<void(const gz::msgs::Boolean &, bool)> ignore =
        [](const gz::msgs::Boolean &, bool) {};
      gz_.Request("/marker_array", commands, ignore);
    }
  }

  void find_armor()
  {
    gz::msgs::Scene scene;
    bool result = false;
    if (!gz_.Request(sim::field::world_path("scene/info"), gz::msgs::Empty{}, 250u, scene, result) ||
      !result)
    {
      return;
    }
    for (const auto & model : scene.model()) {
      auto it = armors_.find(model.name());
      if (it == armors_.end() || it->second.found) {continue;}
      auto & armor = it->second;
      std::array<std::vector<Lamp>, kPanelCount> lamps;
      for (const auto & link : model.link()) {
        for (const auto & visual : link.visual()) {
          const auto panel = panel_index(link, visual);
          if (!panel || !visual.has_material()) {continue;}
          const auto & e = visual.material().emissive();
          lamps.at(*panel).push_back({visual.id(), visual.material(), e.r() || e.g() || e.b()});
        }
      }
      armor.found = std::all_of(lamps.begin(), lamps.end(), [](const auto & panel) {
        return !panel.empty();
      });
      if (armor.found) {armor.lamps = std::move(lamps);}
    }
  }

  bool set_dark(Lamp & lamp, bool dark)
  {
    gz::msgs::Visual command;
    command.set_id(lamp.id);
    auto * material = command.mutable_material();
    material->mutable_ambient()->CopyFrom(lamp.material.ambient());
    material->mutable_diffuse()->CopyFrom(lamp.material.diffuse());
    material->mutable_specular()->CopyFrom(lamp.material.specular());
    material->mutable_emissive()->CopyFrom(lamp.material.emissive());
    if (dark) {
      colour(material->mutable_ambient(), .07F, .07F, .07F);
      colour(material->mutable_diffuse(), .07F, .07F, .07F);
      colour(material->mutable_specular(), 0.F, 0.F, 0.F);
      // Ogre2 treats all-zero emissive as an unscaled emissive texture.
      constexpr float off = 0.00001F;
      colour(material->mutable_emissive(), off, off, off);
    }
    gz::msgs::Boolean reply;
    bool result = false;
    if (!gz_.Request(sim::field::world_path("visual_config"), command, 250u, reply, result) ||
      !result || !reply.data())
    {
      lamp.dark.reset();
      return false;
    }
    lamp.dark = dark;
    return true;
  }

  void update_armor(double time)
  {
    if (armors_.empty() || WallClock::now() < next_visual_config_) {return;}
    if (std::any_of(armors_.begin(), armors_.end(), [](const auto & entry) {
      return !entry.second.found;
    })) {
      find_armor();
    }
    for (auto it = pending_hits_.begin(); it != pending_hits_.end();) {
      if (it->impact > time) {++it; continue;}
      armors_.at(it->robot).lights.at(it->panel).hit(it->impact);
      it = pending_hits_.erase(it);
    }
    for (auto & [name, armor] : armors_) {
      if (!armor.found) {
        next_visual_config_ = WallClock::now() + 1s;
        continue;
      }
      const bool defeated = armor.defeat && time >= *armor.defeat;
      for (int panel = 0; panel < kPanelCount; ++panel) {
        for (auto & lamp : armor.lamps.at(panel)) {
          const bool dark = lamp.emissive ? armor.lights.at(panel).dark(time, defeated) : defeated;
          if (dark != lamp.dark && !set_dark(lamp, dark)) {
            next_visual_config_ = WallClock::now() + 1s;
            return;
          }
        }
      }
    }
  }

  struct Ball
  {
    Flight flight;
    uint64_t id;
    bool shown;
  };
  std::function<double()> clock_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::map<ShotKey, Flight> flights_in_;
  std::vector<Hit> hits_in_;
  std::optional<Eigen::Vector3d> eye_;
  bool stop_ = false;
  std::map<ShotKey, Ball> balls_;
  std::map<std::string, Armor> armors_;
  std::vector<Hit> pending_hits_;
  uint64_t next_id_ = 1;
  WallClock::time_point next_visual_config_{};
  gz::transport::Node gz_;
  std::thread thread_;
};

Display::Display(bool balls, bool blinks, std::function<double()> clock)
: worker_(std::make_unique<Worker>(balls, blinks, std::move(clock))) {}

Display::~Display() = default;

bool Display::balls() const
{
  return worker_->balls;
}

void Display::flight(const std::string & shooter, const Flight & flight)
{
  worker_->flight(shooter, flight);
}

void Display::hit(const std::string & robot, int panel, double impact, bool defeated)
{
  if (worker_->blinks && panel >= 0 && panel < kPanelCount) {
    worker_->hit({robot, panel, impact, defeated});
  }
}

}  // namespace sim::combat_visuals
