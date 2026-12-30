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

// A world system that holds physics at the time lockstep_coordinator last
// released it to (gz.msgs.Time on <release_topic>), so a slow machine waits
// instead of computing something else. It holds in PostUpdate: gz publishes
// /clock before a step's PreUpdate, so the clock nodes see while held is the
// held state's time. Each hold is announced on <held_topic>. The coordinator
// repeats its release while it waits on slow producers, so only <max_wait_s>
// wall with no release at all (a dead coordinator) is a lockstep timeout:
// logged, sent on <timeout_topic>, and physics runs free until the next
// release. With <epoch_zero_scan_topic> the paused world also waits for that
// lidar's scan of time zero. see README.md for design rationale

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
}  // namespace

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
    // The coordinator exits with the rest of the stack, so a gate holding for
    // its release would sit out max_wait_s (30 s in epoch-zero mode) and gz
    // would outlive launch's SIGINT and SIGTERM windows. Server::Stop() emits
    // events::Stop from whichever thread asks (gz_server's main thread on SIGINT).
    stop_conn_ = events.Connect<gz::sim::events::Stop>([stopping = stopping_] {*stopping = true;});
    const auto release = sdf->Get<std::string>("release_topic", "/sim/lockstep/release").first;
    held_pub_ = node_.Advertise<gz::msgs::Time>(
      sdf->Get<std::string>("held_topic", "/sim/lockstep/held").first);
    timeout_pub_ = node_.Advertise<gz::msgs::Time>(
      sdf->Get<std::string>("timeout_topic", "/sim/lockstep/timeout").first);
    max_wait_ = std::chrono::duration<double>(sdf->Get<double>("max_wait_s", 2.0).first);
    // Held at 0 until the first release, or free until then.
    strict_startup_ = sdf->Get<bool>("strict_startup", false).first;
    epoch_zero_pending_ = sdf->Get<bool>("epoch_zero_startup", false).first;
    if (epoch_zero_pending_ && !strict_startup_) {
      throw std::invalid_argument("epoch_zero_startup requires strict_startup");
    }
    // gz sets a lidar's phase in the frame that creates it: with a subscriber it scans at zero,
    // without one its first scans come a step late. A subscription made here, before any model
    // exists, is always there; the ROS bridge's sometimes was not.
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
    // Silence is measured from the later of this hold and the last release (a repeat counts).
    release_->heard = std::max(release_->heard, std::chrono::steady_clock::now());
    // Wait in short slices so a stop request is noticed within 10 ms.
    while (release_->ns <= t && !*stopping_ &&
      std::chrono::steady_clock::now() < release_->heard + wait)
    {
      release_->changed.wait_until(lock, std::min(release_->heard + wait,
        std::chrono::steady_clock::now() + std::chrono::milliseconds(10)));
      if (strict_startup_ && release_->ns <= t && !*stopping_) {held_pub_.Publish(to_msg(t));}
    }
    // Stop was delivered by the server. Re-emitting it races the render thread's join.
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

  // What the release callback sets, on gz-transport's own thread. Shared with the callback:
  // unsubscribing does not wait for one already running, so it may outlive the gate.
  struct Release
  {
    void set(const gz::msgs::Time & msg)
    {
      {
        std::lock_guard<std::mutex> lock(mutex);
        // One in-order publisher; a release behind gz holds at the next step.
        ns = msg.sec() * 1000000000LL + msg.nsec();
        heard = std::chrono::steady_clock::now();
      }
      changed.notify_all();
    }

    std::mutex mutex;
    std::condition_variable changed;
    int64_t ns = kFree;
    std::chrono::steady_clock::time_point heard{};  // last release, or this hold's start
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
  // Shared with the callback, like release_.
  std::shared_ptr<std::atomic<bool>> scanned_ = std::make_shared<std::atomic<bool>>(false);
  std::shared_ptr<Release> release_ = std::make_shared<Release>();
  gz::transport::Node node_;
};

}  // namespace sim

GZ_ADD_PLUGIN(
  ::sim::LockstepGate, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
