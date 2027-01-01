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

#ifndef SIM__MCB_AIM_HPP_
#define SIM__MCB_AIM_HPP_

#include <cstdint>
#include <optional>

#include "AimPlanner.hpp"
#include "LauncherHeat.hpp"
#include "sim/mcb_aim_topics.hpp"

namespace sim::mcb_aim
{

// Raw odom frame.
struct Pose
{
  double x = 0.0, y = 0.0, vel_x = 0.0, vel_y = 0.0;
};

inline aim::AimTuning sentry_tuning()
{
  aim::AimTuning t;
  t.jump_hold_m = 0.010f;
  t.jump_hold_s = 0.060f;
  return t;
}

struct Config
{
  aim::AimTuning tuning = sentry_tuning();
  double shooter_z = 0.0;    // m, pitch pivot, odom z
  bool fire_enabled = true;
  double idle_valid_s = 0.2;
};

struct Fire
{
  double request_s;
  double latency_s;      // request to chamber exit
  double planned_delay_s;  // plan time to chamber exit
};

struct Output
{
  std::optional<aim::Vec3> aim;
  std::optional<Fire> fire;
  bool replanned = false;
};

class Standin
{
public:
  explicit Standin(const Config & config = {});
  const Config & config() const {return config_;}
  void on_state(uint32_t now_ms, const aim::TargetInput & at_receipt);
  void on_idle(uint32_t now_ms, const aim::Vec3 & point);
  void set_firing_window(uint32_t start_ms, uint32_t stop_ms);
  Output tick(uint32_t now_ms, const Pose & pose,
    std::optional<aim::GimbalMotion> measured = std::nullopt);
  bool holding_state() const {return control_.state() == aim::AimControl::State::TRACKING;}

private:
  Config config_;
  aim::AimControl control_;
  subsystems::LauncherHeat heat_;
  std::optional<uint32_t> last_request_ms_;
  std::optional<uint32_t> fire_start_ms_;
  uint32_t fire_duration_ms_ = 0;
  std::optional<aim::Vec3> idle_;
  uint32_t idle_ms_ = 0;
};

}

#endif
