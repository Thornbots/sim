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
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <map>
#include <mutex>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>
#include <unistd.h>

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
constexpr int kPanelCount = 4;
constexpr double kMinimumVisibleS = 0.04;
constexpr auto kMinimumVisibleWall = 100ms;
constexpr auto kMarkerLifetime = 60ms;
constexpr double kLateAddGraceS = 0.06;

std::string marker_namespace()
{
  static std::atomic<uint64_t> next{0};
  return "combat_projectiles_" + std::to_string(getpid()) + "_" + std::to_string(next++);
}

void colour(gz::msgs::Color * value, float r, float g, float b)
{
  value->set_r(r);
  value->set_g(g);
  value->set_b(b);
  value->set_a(1.0);
}

gz::msgs::Marker marker_command(
  const std::string & name, uint64_t id, gz::msgs::Marker::Action action)
{
  gz::msgs::Marker marker;
  marker.set_ns(name);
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
  std::optional<int> panel;
  double time;
};

struct MarkerDelivery
{
  bool needs_update(double sample, double diameter) const
  {
    return last != std::optional{std::pair{sample, diameter}};
  }

  void sent(double sample, double diameter, double time, WallClock::time_point wall_time)
  {
    if (!first_shown) {
      first_shown = time;
      earliest_delete = wall_time + kMinimumVisibleWall;
    }
    refresh_at = time + std::chrono::duration<double>(kMarkerLifetime / 2).count();
    last = std::pair{sample, diameter};
  }

  void disconnected() {last.reset();}
  bool attempted = false;
  std::optional<double> first_shown;
  WallClock::time_point earliest_delete{};
  double refresh_at = 0.;
  std::optional<std::pair<double, double>> last;
};

struct LampState
{
  bool needs_write(bool dark) const {return dark ? !dark_confirmed : needs_restore;}

  void complete(bool dark, bool acknowledged)
  {
    dark_confirmed = dark && acknowledged;
    needs_restore = dark || !acknowledged;
  }

  bool needs_restore = false;
  bool dark_confirmed = false;
};

struct Lamp
{
  uint32_t id;
  gz::msgs::Material material;
  LampState state;
};

struct Armor
{
  std::array<PanelLight, kPanelCount> lights;
  std::array<std::vector<Lamp>, kPanelCount> lamps;
  bool defeated = false;
  bool found = false;
};

struct CameraEye
{
  std::mutex mutex;
  std::optional<Eigen::Vector3d> position;
};

bool service_ready(gz::transport::Node & node, const std::string & service)
{
  std::vector<gz::transport::ServicePublisher> publishers;
  return node.ServiceInfo(service, publishers) && !publishers.empty();
}
}  // namespace

bool DisplayClock::update(double time)
{
  const bool reset = previous && time < *previous;
  previous = time;
  return reset;
}

gz::msgs::Marker ball_marker(
  uint64_t id, const Eigen::Vector3d & position, const Eigen::Vector3d & eye)
{
  constexpr double kBallDiameter = 0.017;
  constexpr double kMinAngularDiameter = 0.012;
  const double diameter = std::max(kBallDiameter, kMinAngularDiameter * (position - eye).norm());
  gz::msgs::Marker marker;
  marker.set_id(id);
  marker.set_action(gz::msgs::Marker::ADD_MODIFY);
  marker.set_type(gz::msgs::Marker::SPHERE);
  marker.set_visibility(gz::msgs::Marker::GUI);
  marker.mutable_lifetime()->set_nsec(
    std::chrono::duration_cast<std::chrono::nanoseconds>(kMarkerLifetime).count());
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
  Worker(
    bool balls, bool armor, std::function<double()> clock,
    std::function<WallClock::time_point()> wall_clock)
  : armor(armor), clock_(std::move(clock)), wall_clock_(std::move(wall_clock))
  {
    if (balls) {
      gz_.Subscribe<gz::msgs::Pose>(
        "/gui/camera/pose", [eye = std::weak_ptr(camera_)](const gz::msgs::Pose & pose) {
          const auto state = eye.lock();
          if (!state) {return;}
          const auto & p = pose.position();
          const Eigen::Vector3d position(p.x(), p.y(), p.z());
          if (!position.allFinite()) {return;}
          std::lock_guard<std::mutex> lock(state->mutex);
          state->position = position;
        });
    }
    try {
      if (balls) {ball_thread_ = std::thread([this] {run_balls();});}
      if (armor) {armor_thread_ = std::thread([this] {run_armor();});}
    } catch (...) {
      stop();
      throw;
    }
  }

  ~Worker() {stop();}

  void flight(const std::string & shooter, const Flight & flight)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sample_clock();
    flights_in_.insert_or_assign({shooter, flight.launch}, flight);
  }

  void hit(const std::string & robot, std::optional<int> panel)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    hits_in_.push_back({robot, panel, sample_clock()});
  }

  const bool armor;

private:
  struct Ball
  {
    Flight flight;
    uint64_t id;
    double received_at;
    MarkerDelivery delivery;
  };

  void stop()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    cv_.notify_all();
    if (ball_thread_.joinable()) {
      ball_thread_.join();
      gz_.Unsubscribe("/gui/camera/pose");
    }
    if (armor_thread_.joinable()) {armor_thread_.join();}
  }

  double sample_clock()
  {
    const auto time = clock_();
    if (clock_state_.update(time)) {
      ++epoch_;
      flights_in_.clear();
      hits_in_.clear();
    }
    return time;
  }

  bool send_markers(const gz::msgs::Marker_V & commands)
  {
    if (!commands.marker_size()) {return true;}
    // A bounded two-way request keeps batches in order. Discovery is checked
    // before sending and short sim-time lifetimes cover lost deletes.
    gz::msgs::Boolean reply;
    bool result = false;
    return gz_.Request("/marker_array", commands, 20u, reply, result) && result && reply.data();
  }

  void run_balls()
  {
    uint64_t epoch = 0;
    bool clear = false;
    for (;;) {
      std::map<ShotKey, Flight> flights;
      double time;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        if (cv_.wait_for(lock, 8ms, [this] {return stop_;})) {break;}
        time = sample_clock();
        if (epoch != epoch_) {
          balls_.clear();
          expired_.clear();
          clear = true;
          epoch = epoch_;
        }
        flights.swap(flights_in_);
      }
      for (const auto & [key, flight] : flights) {
        auto [it, inserted] = balls_.try_emplace(key, Ball{flight, next_id_, time, {}});
        if (inserted) {++next_id_;}
        it->second.flight = flight;
      }
      draw(time, clear);
    }
    if ((!balls_.empty() || !expired_.empty() || clear) && service_ready(gz_, "/marker_array")) {
      gz::msgs::Marker_V commands;
      *commands.add_marker() = marker_command(namespace_, 0, gz::msgs::Marker::DELETE_ALL);
      if (!send_markers(commands)) {send_markers(commands);}
    }
  }

  void draw(double time, bool & clear)
  {
    if (balls_.empty() && expired_.empty() && !clear) {return;}
    const bool ready = service_ready(gz_, "/marker_array");
    const auto wall_time = wall_clock_();
    std::optional<Eigen::Vector3d> eye;
    {
      std::lock_guard<std::mutex> lock(camera_->mutex);
      eye = camera_->position;
    }
    gz::msgs::Marker_V commands;
    struct Update {Ball * ball; double sample, diameter;};
    std::vector<Update> updates;
    if (ready && clear) {
      *commands.add_marker() = marker_command(namespace_, 0, gz::msgs::Marker::DELETE_ALL);
    }
    for (auto it = balls_.begin(); it != balls_.end();) {
      auto & ball = it->second;
      const auto & flight = ball.flight;
      const auto first = ball.delivery.first_shown;
      const bool awaiting_render = first && wall_time < ball.delivery.earliest_delete;
      const double display_end = first ?
        std::max(flight.end, *first + kMinimumVisibleS) :
        std::max(flight.end, ball.received_at) + kLateAddGraceS;
      if (time >= display_end && !awaiting_render) {
        if (ball.delivery.attempted && !clear) {
          expired_.push_back(ball.id);
        }
        it = balls_.erase(it);
        continue;
      }
      ++it;
      if (!ready) {
        ball.delivery.disconnected();
        continue;
      }
      if (time < flight.launch || flight.checked_through < flight.launch) {continue;}
      // A flight that finished before its first draw gets a brief muzzle sample.
      // An already visible ball never advances past the computed contact.
      double sample = std::min(time, flight.checked_through);
      if (time >= flight.end) {
        sample = ball.delivery.last ? ball.delivery.last->first : flight.launch;
      }
      const auto position = flight.trajectory.position(sample - flight.launch);
      const auto camera = eye.value_or(position + Eigen::Vector3d(0., 0., 8.));
      auto marker = ball_marker(ball.id, position, camera);
      marker.set_ns(namespace_);
      const double diameter = marker.scale().x();
      // Gazebo acks the queue. Keep its sim-time lifetime alive while the
      // wall-clock hold gives the GUI time to render, even at high sim rates.
      const bool refresh = awaiting_render && time >= ball.delivery.refresh_at;
      if (clear || refresh || ball.delivery.needs_update(sample, diameter)) {
        *commands.add_marker() = std::move(marker);
        updates.push_back({&ball, sample, diameter});
        ball.delivery.attempted = true;
      }
    }
    if (!ready) {return;}
    for (const auto id : expired_) {
      *commands.add_marker() = marker_command(namespace_, id, gz::msgs::Marker::DELETE_MARKER);
    }
    if (send_markers(commands)) {
      const double acknowledged_at = clock_();
      const auto wall_ack = wall_clock_();
      for (const auto & update : updates) {
        update.ball->delivery.sent(update.sample, update.diameter, acknowledged_at, wall_ack);
      }
      clear = false;
      expired_.clear();
    }
  }

  void run_armor()
  {
    uint64_t epoch = 0;
    for (;;) {
      std::vector<Hit> hits;
      double time;
      bool reset, stopping;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        stopping = cv_.wait_for(lock, 8ms, [this] {return stop_;});
        time = sample_clock();
        reset = epoch != epoch_;
        epoch = epoch_;
        hits.swap(hits_in_);
      }
      if (reset) {restore_armor(true);}
      for (const auto & hit : hits) {
        if (!hit.panel) {
          armors_[hit.robot].defeated = true;
        } else if (!stopping) {
          armors_[hit.robot].lights.at(*hit.panel).hit(hit.time);
        }
      }
      if (stopping) {
        restore_armor(false);
        next_scene_query_ = {};
        update_armor(time);
        break;
      }
      update_armor(time);
    }
  }

  void find_armor()
  {
    const auto service = sim::field::world_path("scene/info");
    if (!service_ready(gz_, service)) {return;}
    gz::msgs::Scene scene;
    bool result = false;
    if (!gz_.Request(service, gz::msgs::Empty{}, 150u, scene, result) || !result)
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
          lamps.at(*panel).push_back({visual.id(), visual.material(), {}});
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
    const auto service = sim::field::world_path("visual_config");
    if (!service_ready(gz_, service)) {return false;}
    gz::msgs::Boolean reply;
    bool result = false;
    const bool accepted = gz_.Request(service, command, 30u, reply, result) &&
      result && reply.data();
    lamp.state.complete(dark, accepted);
    return accepted;
  }

  bool apply_panel(std::vector<Lamp> & lamps, bool dark)
  {
    bool complete = true;
    for (auto & lamp : lamps) {
      if (lamp.state.needs_write(dark) && !set_dark(lamp, dark)) {
        complete = false;
        if (dark) {break;}
      }
    }
    return complete;
  }

  void restore_armor(bool reset)
  {
    bool restored = true;
    for (auto & [name, armor] : armors_) {
      if (armor.defeated && !reset) {continue;}
      armor.defeated = false;
      for (auto & light : armor.lights) {light.cancel();}
      for (auto & panel : armor.lamps) {
        if (!apply_panel(panel, false) && !reset) {
          restored &= apply_panel(panel, false);
        }
      }
    }
    if (!restored && !reset) {
      std::cerr << "Combat display could not restore every armor light at shutdown" << std::endl;
    }
  }

  void update_armor(double time)
  {
    // Restore every expired or failed blink before trying discovery or dimming.
    bool searching = false;
    for (auto & [name, armor] : armors_) {
      if (!armor.found) {
        searching |= armor.defeated || std::any_of(
          armor.lights.begin(), armor.lights.end(),
          [time](const PanelLight & light) {return light.dark(time, false);});
        continue;
      }
      for (int panel = 0; panel < kPanelCount; ++panel) {
        if (!armor.lights.at(panel).dark(time, armor.defeated)) {
          apply_panel(armor.lamps.at(panel), false);
        }
      }
    }
    if (searching && WallClock::now() >= next_scene_query_) {
      find_armor();
      next_scene_query_ = WallClock::now() + 200ms;
    }
    for (auto & [name, armor] : armors_) {
      if (!armor.found) {continue;}
      for (int panel = 0; panel < kPanelCount; ++panel) {
        auto & light = armor.lights.at(panel);
        auto & lamps = armor.lamps.at(panel);
        if (light.dark(clock_(), armor.defeated) && !apply_panel(lamps, true) && !armor.defeated) {
          light.cancel();
          apply_panel(lamps, false);
        }
      }
    }
  }

  std::function<double()> clock_;
  std::function<WallClock::time_point()> wall_clock_;
  std::mutex mutex_;
  std::condition_variable cv_;
  DisplayClock clock_state_;
  uint64_t epoch_ = 0;
  std::map<ShotKey, Flight> flights_in_;
  std::vector<Hit> hits_in_;
  const std::string namespace_ = marker_namespace();
  std::shared_ptr<CameraEye> camera_ = std::make_shared<CameraEye>();
  bool stop_ = false;
  std::map<ShotKey, Ball> balls_;
  std::vector<uint64_t> expired_;
  std::map<std::string, Armor> armors_;
  uint64_t next_id_ = 1;
  WallClock::time_point next_scene_query_{};
  gz::transport::Node gz_;
  std::thread ball_thread_, armor_thread_;
};

Display::Display(
  bool balls, bool armor, std::function<double()> clock,
  std::function<WallClock::time_point()> wall_clock)
: worker_(std::make_unique<Worker>(balls, armor, std::move(clock), std::move(wall_clock))) {}

Display::~Display() = default;

void Display::flight(const std::string & shooter, const Flight & flight)
{
  worker_->flight(shooter, flight);
}

void Display::hit(const std::string & robot, int panel)
{
  if (worker_->armor && panel >= 0 && panel < kPanelCount) {
    worker_->hit(robot, panel);
  }
}

void Display::defeat(const std::string & robot)
{
  if (worker_->armor) {worker_->hit(robot, std::nullopt);}
}

}  // namespace sim::combat_visuals
