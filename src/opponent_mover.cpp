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

// A gz system that moves its model along a path every physics step: it
// holds the newest gz.msgs.Odometry on <topic> (target_driver's path,
// bridged from ROS) and sets the model's world pose to it carried forward
// at its velocity and yaw rate to the step's sim time, at height <z>.
// Past <stale_s> without a sample the model holds still. Teleporting from
// With <path_hz> (lockstep) it waits for the path sample of the latest tick before this step, so
// which sample carries it forward never depends on message timing. No sample within <max_wait_s>
// wall is a lockstep timeout: logged, sent on <timeout_topic>, and the server stops.
// Python moved it in 4-36 cm jumps; VelocityControl moved only the first
// robot spawned (2026-09-29). see README.md for design rationale

#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/time.pb.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocityReset.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

namespace sim
{

class OpponentMover
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager & events) override
  {
    events_ = &events;
    // A stop request must end the wait below, which holds the simulation thread.
    stop_conn_ = events.Connect<gz::sim::events::Stop>([stopping = stopping_] {*stopping = true;});
    model_ = gz::sim::Model(entity);
    const std::string topic = sdf->Get<std::string>(
      "topic", "/model/" + model_.Name(ecm) + "/path").first;
    z_ = sdf->Get<double>("z", 0.0).first;
    stale_s_ = sdf->Get<double>("stale_s", 0.1).first;
    path_hz_ = sdf->Get<double>("path_hz", 0.0).first;
    // The coordinator's deadlock guard: a loaded host may be slow, only a dead peer is this late.
    max_wait_ = std::chrono::duration<double>(sdf->Get<double>("max_wait_s", 60.0).first);
    if (path_hz_ > 0.0) {
      timeout_pub_ = node_.Advertise<gz::msgs::Time>(
        sdf->Get<std::string>("timeout_topic", "/sim/lockstep/timeout").first);
    }
    topic_ = topic;
    const std::function<void(const gz::msgs::Odometry &)> on_path =
      [paths = paths_](const gz::msgs::Odometry & msg) {paths->add(msg);};
    node_.Subscribe(topic, on_path);
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused || failed_ || *stopping_) {
      return;
    }
    std::optional<gz::msgs::Odometry> path;
    {
      std::unique_lock<std::mutex> lock(paths_->mutex);
      if (path_hz_ > 0.0 && !paths_->newest &&
        info.simTime.count() - info.dt.count() >=
        static_cast<int64_t>(std::ceil(1000.0 / path_hz_)) * 1000000)
      {
        // The first sample has been published: the step it starts on must not depend on timing.
        if (!wait(lock, [&] {return paths_->newest.has_value();}, info.simTime)) {return;}
      }
      if (path_hz_ > 0.0 && paths_->newest) {
        // The newest tick the clock has published: ticks are ceil(k / hz) ms, and /clock
        // reaches the step before this one.
        const int64_t before = info.simTime.count() - info.dt.count();
        int64_t k = static_cast<int64_t>(std::floor(before * 1e-9 * path_hz_)) + 1;
        int64_t tick = 0;
        do {
          --k;
          tick = static_cast<int64_t>(std::ceil(k * 1000.0 / path_hz_)) * 1000000;
        } while (tick > before && k > 0);
        const auto stamp_ns = [](const gz::msgs::Odometry & m) {
            return static_cast<int64_t>(m.header().stamp().sec()) * 1000000000 +
                   m.header().stamp().nsec();
          };
        const double age = (before - stamp_ns(*paths_->newest)) * 1e-9;
        // Wait only for a tick the producer makes: its first sample carries its first tick
        // (17 ms at 60 Hz), and a long board boot lets that sample arrive while the clock is
        // still at zero, so no sample for the earlier ticks will ever come.
        if (age <= stale_s_ && tick >= paths_->first_stamp) {
          if (!wait(lock, [&] {return paths_->samples.count(tick) > 0;}, info.simTime)) {return;}
        }
        // That tick's own sample, even when a newer one has already arrived: which of the
        // two a step used must not depend on message timing. Before the first tick there is
        // none, and the model holds still (never the newest sample: it is ahead of the clock).
        auto it = paths_->samples.upper_bound(tick);
        if (it != paths_->samples.begin()) {
          path = std::prev(it)->second;
        }
      }
      if (!path && path_hz_ <= 0.0) {
        path = paths_->newest;
      }
    }
    if (!path) {
      return;
    }
    const double t = std::chrono::duration<double>(info.simTime).count();
    const double dt = t - (path->header().stamp().sec() + path->header().stamp().nsec() * 1e-9);
    if (dt < -stale_s_ || dt > stale_s_) {
      return;
    }
    const auto & p = path->pose();
    const auto & v = path->twist();
    const auto & q = p.orientation();
    const double yaw = std::atan2(
      2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
    const auto world_velocity = gz::math::Quaterniond(
      q.w(), q.x(), q.y(), q.z()).RotateVector(
      gz::math::Vector3d(v.linear().x(), v.linear().y(), v.linear().z()));
    if (path_hz_ > 0.0) {
      // Head angles ride in the path's twist (angular x yaw, y pitch), set directly so the
      // head's PID and its reaction on the chassis cannot depend on message timing.
      const double heads[2] = {v.angular().x(), v.angular().y()};
      const char * names[2] = {"headlink", "headpitch"};
      for (int i = 0; i < 2; ++i) {
        const auto joint = model_.JointByName(ecm, names[i]);
        if (joint == gz::sim::kNullEntity) {continue;}
        auto * reset = ecm.Component<gz::sim::components::JointPositionReset>(joint);
        if (reset) {
          *reset = gz::sim::components::JointPositionReset({heads[i]});
        } else {
          ecm.CreateComponent(joint, gz::sim::components::JointPositionReset({heads[i]}));
        }
        // Kinematic: no velocity left to integrate between steps.
        auto * still = ecm.Component<gz::sim::components::JointVelocityReset>(joint);
        if (still) {
          *still = gz::sim::components::JointVelocityReset({0.0});
        } else {
          ecm.CreateComponent(joint, gz::sim::components::JointVelocityReset({0.0}));
        }
      }
    }
    model_.SetWorldPoseCmd(
      ecm, gz::math::Pose3d(
        p.position().x() + world_velocity.X() * dt,
        p.position().y() + world_velocity.Y() * dt, z_,
        0.0, 0.0, yaw + v.angular().z() * dt));
  }

private:
  // False if the run is stopping, or if the sample never came and this stops it.
  template<typename Predicate>
  bool wait(
    std::unique_lock<std::mutex> & lock, Predicate found,
    const std::chrono::steady_clock::duration & sim_time)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(max_wait_);
    while (!found()) {
      if (*stopping_) {return false;}
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        failed_ = true;
        const int64_t ns = std::chrono::nanoseconds(sim_time).count();
        gzerr << "OpponentMover: lockstep timeout: no path sample on " << topic_
              << " for the step to " << ns * 1e-9 << " s after " << max_wait_.count() << " s wall; stopping" << std::endl;
        gz::msgs::Time msg;
        msg.set_sec(ns / 1000000000);
        msg.set_nsec(ns % 1000000000);
        timeout_pub_.Publish(msg);
        events_->Emit<gz::sim::events::Stop>();
        return false;
      }
      paths_->arrived.wait_until(lock, std::min(deadline, now + std::chrono::milliseconds(10)));
    }
    return true;
  }

  // What the path callback fills, on gz-transport's own thread. Shared with the callback:
  // unsubscribing does not wait for one already running, so it may outlive the mover.
  struct Paths
  {
    void add(const gz::msgs::Odometry & msg)
    {
      {
        std::lock_guard<std::mutex> lock(mutex);
        newest = msg;
        const int64_t stamp = static_cast<int64_t>(msg.header().stamp().sec()) * 1000000000 +
          msg.header().stamp().nsec();
        samples[stamp] = msg;
        first_stamp = std::min(first_stamp, stamp);
        while (samples.size() > 32) {samples.erase(samples.begin());}
      }
      arrived.notify_all();
    }

    std::mutex mutex;
    std::condition_variable arrived;
    std::optional<gz::msgs::Odometry> newest;
    std::map<int64_t, gz::msgs::Odometry> samples;  // by stamp, the newest few
    int64_t first_stamp = std::numeric_limits<int64_t>::max();  // earliest stamp ever received
  };

  gz::sim::Model model_{gz::sim::kNullEntity};
  double z_ = 0.0, stale_s_ = 0.1, path_hz_ = 0.0;
  std::string topic_;
  std::chrono::duration<double> max_wait_{60.0};
  bool failed_ = false;
  gz::sim::EventManager * events_ = nullptr;
  std::shared_ptr<std::atomic<bool>> stopping_ = std::make_shared<std::atomic<bool>>(false);
  gz::common::ConnectionPtr stop_conn_;
  gz::transport::Node::Publisher timeout_pub_;
  std::shared_ptr<Paths> paths_ = std::make_shared<Paths>();
  gz::transport::Node node_;
};

}  // namespace sim

GZ_ADD_PLUGIN(
  ::sim::OpponentMover, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
