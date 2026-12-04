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

// Draws the referee HUD (role sticker and referee HP) above every match robot
// as gz markers and lights each Light Indicator's HP segments, from
// /sim/match/referee and the robots' gz poses. Display only: it feeds nothing
// back into the match. see README.md#referee-hud

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <stdexcept>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "gz/msgs/boolean.pb.h"
#include "gz/msgs/empty.pb.h"
#include "gz/msgs/marker.pb.h"
#include "gz/msgs/marker_v.pb.h"
#include "gz/msgs/pose.pb.h"
#include "gz/msgs/pose_v.pb.h"
#include "gz/msgs/scene.pb.h"
#include "gz/msgs/visual.pb.h"
#include "gz/transport/Node.hh"
#include "rclcpp/rclcpp.hpp"
#include "sim/combat.hpp"
#include "sim/field.hpp"
#include "sim/icon_image.hpp"
#include "sim/match_scenario.hpp"
#include "sim/referee_hud.hpp"

namespace
{

using sim::referee_hud::Vector3;

Eigen::Isometry3d isometry(const gz::msgs::Pose & pose)
{
  const auto & p = pose.position();
  const auto & q = pose.orientation();
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z()).normalized().toRotationMatrix();
  result.translation() = Vector3(p.x(), p.y(), p.z());
  return result;
}

// The icon's lit pixels on a grid at most `cells` wide or high.
sim::referee_hud::Mask load_icon(const std::string & path, int cells)
{
  const auto icon = sim::icon_image::load(path);
  const int w = icon.width, h = icon.height;
  const double step = static_cast<double>(std::max(w, h)) / cells;
  sim::referee_hud::Mask mask;
  mask.width = std::max(1, static_cast<int>(std::lround(w / step)));
  mask.height = std::max(1, static_cast<int>(std::lround(h / step)));
  for (int y = 0; y < mask.height; ++y) {
    for (int x = 0; x < mask.width; ++x) {
      double sum = 0;
      int count = 0;
      for (int py = static_cast<int>(y * step); py < std::min(h, static_cast<int>((y + 1) * step));
        ++py)
      {
        for (int px = static_cast<int>(x * step); px < std::min(w, static_cast<int>((x + 1) * step));
          ++px)
        {
          sum += icon.at(px, py);
          ++count;
        }
      }
      mask.lit.push_back(count && sum / count > 0.35);
    }
  }
  return mask;
}

void set_colour(gz::msgs::Color * colour, const sim::referee_hud::Rgba & rgba)
{
  colour->set_r(rgba[0]);
  colour->set_g(rgba[1]);
  colour->set_b(rgba[2]);
  colour->set_a(rgba[3]);
}

}  // namespace

class RefereeHud : public rclcpp::Node
{
public:
  RefereeHud()
  : Node("referee_hud")
  {
    robots_ = declare_parameter<std::vector<std::string>>(
      "robots", {"sentry", "ally_0", "opponent_0", "opponent_1"});
    show_badges_ = declare_parameter("show_badges", true);
    settings_.height = declare_parameter("height_m", settings_.height);
    settings_.ref_distance = declare_parameter("ref_distance_m", settings_.ref_distance);
    settings_.fallback_distance = declare_parameter(
      "fallback_distance_m", settings_.fallback_distance);
    // Until the GUI reports its camera: the follow camera's fixed heading and tilt.
    view_yaw_ = declare_parameter("view_yaw", 2.35);
    view_pitch_ = declare_parameter("view_pitch", 0.72);
    const double rate = declare_parameter("rate_hz", 30.0);
    if (show_badges_) {configure_badges();}
    const auto & teams = sim::match_scenario::teams();
    const auto & roles = sim::match_scenario::roles();
    std::vector<std::string> known_robots;
    for (const auto & name : robots_) {
      if (!teams.count(name) || !roles.count(name)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "unknown robot '%s' in robots; skipping", name.c_str());
        continue;
      }
      known_robots.push_back(name);
      hp_[name] = sim::combat::Referee::kStartHp;
      lit_names_.insert(name);
      team_[name] = teams.at(name);
      if (show_badges_) {
        role_[name] = roles.at(name);
        gz_.Subscribe<gz::msgs::Pose_V>("/model/" + name + "/pose",
          [this, name](const gz::msgs::Pose_V & message) {on_pose(name, message);});
      }
    }
    robots_ = std::move(known_robots);
    referee_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/sim/match/referee", rclcpp::QoS(10).reliable().transient_local(),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & status : message->status) {
          if (!hp_.count(status.name)) {continue;}
          for (const auto & value : status.values) {
            if (value.key == "hp") {
              try {
                size_t end = 0;
                const int parsed = std::stoi(value.value, &end);
                if (end != value.value.size()) {
                  throw std::invalid_argument("trailing characters");
                }
                hp_[status.name] = parsed;
              } catch (const std::exception &) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                  "ignoring non-integer hp '%s' for %s",
                  value.value.c_str(), status.name.c_str());
              }
            } else if (value.key == "team") {
              if (value.value == "red" || value.value == "blue") {
                team_[status.name] = value.value;
              } else {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                  "ignoring unknown team '%s' for %s",
                  value.value.c_str(), status.name.c_str());
              }
            }
          }
        }
      });
    // Wall time: the HUD must keep up with the GUI even while sim time crawls in lockstep.
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] {
        light_indicators();
        if (show_badges_) {draw();}
      });
  }

  ~RefereeHud() override
  {
    if (!show_badges_) {return;}
    gz::msgs::Marker clear;
    clear.set_ns("referee_hud");
    clear.set_action(gz::msgs::Marker::DELETE_ALL);
    gz_.Request("/marker", clear);
  }

private:
  void configure_badges()
  {
    const auto share = ament_index_cpp::get_package_share_directory("sim");
    const auto cells = static_cast<int>(declare_parameter("icon_cells", 48));
    for (const auto & [role, file] : std::map<std::string, std::string>{
        {"sentry", "rm2026_fig5_sentry.png"}, {"standard", "rm2026_fig3_standard_3.png"}})
    {
      const auto icon = declare_parameter("icon_" + role,
          share + "/urdf/sentry_v2/textures/" + file);
      if (std::filesystem::exists(icon)) {
        icons_[role] = load_icon(icon, cells);
      } else {
        RCLCPP_WARN(get_logger(), "no %s sticker at %s; badges show %c", role.c_str(),
          icon.c_str(), sim::referee_hud::fallback_number(role));
        icons_[role] = sim::referee_hud::digit(sim::referee_hud::fallback_number(role));
      }
    }
    gz_.Subscribe<gz::msgs::Pose>("/gui/camera/pose",
      [this](const gz::msgs::Pose & pose) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_ = isometry(pose);
      });
  }

  // gz moves the sentry's free root link inside its model; opponents move the model itself.
  void on_pose(const std::string & name, const gz::msgs::Pose_V & message)
  {
    const gz::msgs::Pose * model = nullptr, * root = nullptr;
    for (const auto & pose : message.pose()) {
      if (pose.name() == name) {model = &pose;}
      if (pose.name() == name + "::root") {root = &pose;}
    }
    if (!model || !root) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    position_[name] = (isometry(*model) * isometry(*root)).translation();
  }

  void draw()
  {
    gz::msgs::Marker_V markers;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Redraw only when an input moved, so an idle scene costs nothing.
      std::vector<double> inputs;
      for (const auto & name : robots_) {
        const auto found = position_.find(name);
        if (found != position_.end()) {
          inputs.insert(inputs.end(), found->second.data(), found->second.data() + 3);
        }
        inputs.push_back(hp_.at(name));
        inputs.push_back(team_.at(name) == "red" ? 1.0 : 0.0);
      }
      if (camera_) {
        inputs.insert(inputs.end(), camera_->matrix().data(), camera_->matrix().data() + 16);
      }
      if (inputs == drawn_) {return;}
      drawn_ = std::move(inputs);
      for (size_t index = 0; index < robots_.size(); ++index) {
        const auto & name = robots_[index];
        const auto found = position_.find(name);
        if (found == position_.end()) {continue;}
        const sim::referee_hud::Robot robot{team_.at(name), hp_.at(name),
          sim::combat::Referee::kStartHp, found->second};
        const Vector3 anchor = robot.position + Vector3(0, 0, settings_.height);
        sim::referee_hud::View view;
        if (camera_) {
          view = {camera_->translation(), -camera_->linear().col(1), camera_->linear().col(2)};
        } else {
          view = sim::referee_hud::fallback_view(view_yaw_, view_pitch_, anchor,
              settings_.fallback_distance);
        }
        const auto shapes = sim::referee_hud::layout(robot, icons_.at(role_.at(name)), view, settings_);
        // Fixed slots per part, so a bar that empties deletes its stale fill.
        static const std::vector<std::string> kParts =
        {"plate", "badge", "icon", "bar_empty", "bar_fill", "hp"};
        for (size_t slot = 0; slot < kParts.size(); ++slot) {
          auto * marker = markers.add_marker();
          marker->set_ns("referee_hud");
          marker->set_id(index * kParts.size() + slot + 1);
          const auto shape = std::find_if(shapes.begin(), shapes.end(),
              [&](const auto & s) {return s.part == kParts[slot];});
          if (shape == shapes.end()) {
            marker->set_action(gz::msgs::Marker::DELETE_MARKER);
            continue;
          }
          marker->set_action(gz::msgs::Marker::ADD_MODIFY);
          marker->set_type(gz::msgs::Marker::TRIANGLE_LIST);
          marker->set_visibility(gz::msgs::Marker::GUI);
          marker->mutable_pose()->mutable_orientation()->set_w(1.0);
          auto * scale = marker->mutable_scale();
          scale->set_x(1.0);
          scale->set_y(1.0);
          scale->set_z(1.0);
          auto * material = marker->mutable_material();
          // Unlit: the colour on screen is the emissive one, untouched by scene lights.
          set_colour(material->mutable_ambient(), {0.F, 0.F, 0.F, shape->rgba[3]});
          set_colour(material->mutable_diffuse(), {0.F, 0.F, 0.F, shape->rgba[3]});
          set_colour(material->mutable_emissive(), shape->rgba);
          for (const auto & p : shape->triangles) {
            auto * point = marker->add_point();
            point->set_x(p.x());
            point->set_y(p.y());
            point->set_z(p.z());
          }
        }
      }
    }
    // MarkerManager serves /marker_array as Marker_V -> Boolean, so this is not a one-way request.
    if (markers.marker_size()) {
      std::function<void(const gz::msgs::Boolean &, const bool)> ignore =
        [](const gz::msgs::Boolean &, const bool) {};
      gz_.Request("/marker_array", markers, ignore);
    }
  }

  // One writer applies each indicator update in order. The SDF starts fully lit.
  void light_indicators()
  {
    if (!rclcpp::ok() || std::chrono::steady_clock::now() < next_visual_config_) {return;}
    std::map<std::string, std::pair<int, std::string>> lit;  // segments, team
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & name : robots_) {
        lit[name] = {sim::referee_hud::lit_segments(hp_.at(name),
            sim::combat::Referee::kStartHp, kSegments), team_.at(name)};
      }
    }
    const auto & initial_teams = sim::match_scenario::teams();
    for (const auto & [name, state] : lit) {
      if (!rclcpp::ok()) {return;}
      const int count = state.first;
      const auto it = shown_.find(name);
      const int previous = it != shown_.end() ? it->second.first : kSegments;
      const std::string & previous_team = it != shown_.end() ? it->second.second :
        initial_teams.at(name);
      const bool team_changed = state.second != previous_team;
      if (previous == count && !team_changed) {continue;}
      if (!segments_.count(name) && !find_segments(name)) {continue;}
      const auto team = sim::referee_hud::team_colour(state.second);
      bool applied = true;
      for (const auto & [k, id] : segments_.at(name)) {
        if (!rclcpp::ok()) {return;}
        const bool on = k < kSegments ? k < count : count > 0;
        const bool was_on = k < kSegments ? k < previous : previous > 0;
        if (on == was_on && !(team_changed && on)) {continue;}
        gz::msgs::Visual visual;
        visual.set_id(id);
        auto * material = visual.mutable_material();
        const sim::referee_hud::Rgba colour = on ? team :
          sim::referee_hud::Rgba{0.07F, 0.07F, 0.07F, 1.F};
        set_colour(material->mutable_ambient(), colour);
        set_colour(material->mutable_diffuse(), colour);
        set_colour(material->mutable_emissive(), on ? team :
          sim::referee_hud::Rgba{0.F, 0.F, 0.F, 1.F});
        gz::msgs::Boolean reply;
        bool result = false;
        if (!gz_.Request(sim::field::world_path("visual_config"), visual, 250u, reply, result) ||
          !result || !reply.data())
        {
          applied = false;
          next_visual_config_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
          break;
        }
      }
      if (applied) {shown_[name] = state;}
      else {break;}
    }
  }

  // Scene visual IDs. The two auxiliary lights follow the main HP segments.
  bool find_segments(const std::string & name)
  {
    const auto now = std::chrono::steady_clock::now();
    if (now < next_scene_query_) {return false;}
    next_scene_query_ = now + std::chrono::seconds(1);
    gz::msgs::Scene scene;
    bool result = false;
    if (!gz_.Request(sim::field::world_path("scene/info"), gz::msgs::Empty{}, 500u, scene,
      result) || !result)
    {
      return false;
    }
    for (const auto & model : scene.model()) {
      if (!lit_names_.count(model.name())) {continue;}
      std::map<int, uint64_t> found;
      for (const auto & link : model.link()) {
        for (const auto & visual : link.visual()) {
          const auto & visual_name = visual.name();
          const auto at = visual_name.find(kSegmentName);
          if (at != std::string::npos) {
            found[std::stoi(visual_name.substr(at + kSegmentName.size()))] = visual.id();
          } else if (visual_name.find("light_indicator_aux_l") != std::string::npos) {
            found[kSegments] = visual.id();
          } else if (visual_name.find("light_indicator_aux_r") != std::string::npos) {
            found[kSegments + 1] = visual.id();
          }
        }
      }
      if (static_cast<int>(found.size()) == kSegments + 2) {
        segments_[model.name()] = std::move(found);
      }
    }
    return segments_.count(name) > 0;
  }

  static constexpr int kSegments = 10;  // urdf/sentry_v2.urdf.xacro hp_segments
  inline static const std::string kSegmentName = "light_indicator_hp_";
  std::map<std::string, std::map<int, uint64_t>> segments_;
  std::map<std::string, std::pair<int, std::string>> shown_;
  std::set<std::string> lit_names_;
  std::chrono::steady_clock::time_point next_scene_query_{};
  std::chrono::steady_clock::time_point next_visual_config_{};

  std::vector<std::string> robots_;
  bool show_badges_;
  sim::referee_hud::Settings settings_;
  double view_yaw_, view_pitch_;
  std::mutex mutex_;
  std::map<std::string, sim::referee_hud::Mask> icons_;
  std::map<std::string, std::string> role_;
  std::map<std::string, int> hp_;
  std::map<std::string, std::string> team_;
  std::map<std::string, Vector3> position_;
  std::optional<Eigen::Isometry3d> camera_;
  std::vector<double> drawn_;
  gz::transport::Node gz_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr referee_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RefereeHud>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
