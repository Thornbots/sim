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

// Holds in PostUpdate: gz publishes /clock before PreUpdate, so while held, nodes see the
// held state's time.

#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/time.pb.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Events.hh>
#include <gz/transport/Node.hh>

namespace sim
{

namespace
{
constexpr int64_t kFree = std::numeric_limits<int64_t>::max();

gz::msgs::Time to_msg(int64_t ns)
{
  gz::msgs::Time msg;
  msg.set_sec(ns / 1000000000);
  msg.set_nsec(ns % 1000000000);
  return msg;
}
}

class LockstepGate
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPostUpdate
{
public:
  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager & events) override
  {
    events_ = &events;
    // A held gate must also end on Stop, or gz outlives launch's SIGINT and SIGTERM windows.
    stop_conn_ = events.Connect<gz::sim::events::Stop>([stopping = stopping_] {*stopping = true;});
    const auto release = sdf->Get<std::string>("release_topic", "/sim/lockstep/release").first;
    held_pub_ = node_.Advertise<gz::msgs::Time>(
      sdf->Get<std::string>("held_topic", "/sim/lockstep/held").first);
    timeout_pub_ = node_.Advertise<gz::msgs::Time>(
      sdf->Get<std::string>("timeout_topic", "/sim/lockstep/timeout").first);
    max_wait_ = std::chrono::duration<double>(sdf->Get<double>("max_wait_s", 2.0).first);
    strict_startup_ = sdf->Get<bool>("strict_startup", false).first;
    epoch_zero_pending_ = sdf->Get<bool>("epoch_zero_startup", false).first;
    if (epoch_zero_pending_ && !strict_startup_) {
      throw std::invalid_argument("epoch_zero_startup requires strict_startup");
    }
    scan_topic_ = sdf->Get<std::string>("epoch_zero_scan_topic", "").first;
    if (!scan_topic_.empty()) {
      if (!epoch_zero_pending_) {
        throw std::invalid_argument("epoch_zero_scan_topic requires epoch_zero_startup");
      }
      const std::function<void(const gz::msgs::LaserScan &)> on_scan =
        [scanned = scanned_](const gz::msgs::LaserScan & msg) {
          const auto & stamp = msg.header().stamp();
          if (stamp.sec() == 0 && stamp.nsec() == 0) {*scanned = true;}
        };
      if (!node_.Subscribe(scan_topic_, on_scan)) {
        throw std::invalid_argument("epoch_zero_scan_topic cannot be subscribed: " + scan_topic_);
      }
    }
    const bool hold_at_start = strict_startup_ || sdf->Get<bool>("hold_at_start", false).first;
    release_->ns = hold_at_start ? 0 : kFree;
    const std::function<void(const gz::msgs::Time &)> on_release =
      [state = release_](const gz::msgs::Time & msg) {state->set(msg);};
    node_.Subscribe(release, on_release);
    gzmsg << "LockstepGate: releases on " << release << ", "
          << (hold_at_start ? "held" : "free") << " until the first" << std::endl;
  }

  void PostUpdate(const gz::sim::UpdateInfo & info, const gz::sim::EntityComponentManager &) override
  {
    if (*stopping_) {return;}
    const int64_t t = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    std::unique_lock<std::mutex> lock(release_->mutex);
    // Paused updates must return so scene/create services can finish startup.
    if (epoch_zero_pending_) {
      if (!info.paused || t != 0) {
        gzerr << "LockstepGate: epoch zero startup requires a paused world at zero; stopping"
              << std::endl;
        timeout_pub_.Publish(to_msg(t));
        events_->Emit<gz::sim::events::Stop>();
        return;
      }
      const auto now = std::chrono::steady_clock::now();
      if (!startup_deadline_) {
        startup_deadline_ = now +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(max_wait_);
      }
      if (now >= *startup_deadline_) {
        gzerr << "LockstepGate: lockstep timeout held at epoch zero"
              << (scanned() ? "" : " with no scan stamped 0 on " + scan_topic_)
              << "; stopping strict session" << std::endl;
        timeout_pub_.Publish(to_msg(0));
        events_->Emit<gz::sim::events::Stop>();
        return;
      }
      if (release_->ns > 0 && scanned()) {
        epoch_zero_pending_ = false;
        events_->Emit<gz::sim::events::Pause>(false);
      } else {
        held_pub_.Publish(to_msg(0));
      }
      return;
    }
    if (info.paused) {return;}
    if (t < release_->ns) {
      return;
    }
    held_pub_.Publish(to_msg(t));
    const auto wait = std::chrono::duration_cast<std::chrono::steady_clock::duration>(max_wait_);
    release_->heard = std::max(release_->heard, std::chrono::steady_clock::now());
    while (release_->ns <= t && !*stopping_ &&
      std::chrono::steady_clock::now() < release_->heard + wait)
    {
      release_->changed.wait_until(lock, std::min(release_->heard + wait,
        std::chrono::steady_clock::now() + std::chrono::milliseconds(10)));
      if (strict_startup_ && release_->ns <= t && !*stopping_) {held_pub_.Publish(to_msg(t));}
    }
    // Don't re-emit Stop: it races the render thread's join.
    if (*stopping_) {return;}
    const bool released = release_->ns > t;
    if (!released) {
      ++timeouts_;
      if (strict_startup_) {
        gzerr << "LockstepGate: lockstep timeout held at " << t * 1e-9
              << " s; stopping strict session" << std::endl;
        timeout_pub_.Publish(to_msg(t));
        events_->Emit<gz::sim::events::Stop>();
        return;
      }
      gzerr << "LockstepGate: lockstep timeout " << timeouts_ << " held at " << t * 1e-9
            << " s; running free until the next release" << std::endl;
      timeout_pub_.Publish(to_msg(t));
      release_->ns = kFree;
    }
  }

private:
  bool scanned() const {return scan_topic_.empty() || *scanned_;}

  // Shared with the callback: unsubscribing doesn't wait for one already running, so it may
  // outlive the gate. scanned_ too.
  struct Release
  {
    void set(const gz::msgs::Time & msg)
    {
      {
        std::lock_guard<std::mutex> lock(mutex);
        ns = msg.sec() * 1000000000LL + msg.nsec();
        heard = std::chrono::steady_clock::now();
      }
      changed.notify_all();
    }

    std::mutex mutex;
    std::condition_variable changed;
    int64_t ns = kFree;
    std::chrono::steady_clock::time_point heard{};
  };

  gz::transport::Node::Publisher held_pub_, timeout_pub_;
  std::chrono::duration<double> max_wait_{2.0};
  int timeouts_ = 0;
  bool strict_startup_ = false;
  bool epoch_zero_pending_ = false;
  std::optional<std::chrono::steady_clock::time_point> startup_deadline_;
  gz::sim::EventManager * events_ = nullptr;
  std::shared_ptr<std::atomic<bool>> stopping_ = std::make_shared<std::atomic<bool>>(false);
  gz::common::ConnectionPtr stop_conn_;
  std::string scan_topic_;
  std::shared_ptr<std::atomic<bool>> scanned_ = std::make_shared<std::atomic<bool>>(false);
  std::shared_ptr<Release> release_ = std::make_shared<Release>();
  gz::transport::Node node_;
};

}

GZ_ADD_PLUGIN(
  ::sim::LockstepGate, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
