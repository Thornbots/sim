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
    stop_conn_ = events.Connect<gz::sim::events::Stop>([stopping = stopping_] {*stopping = true;});
    model_ = gz::sim::Model(entity);
    const std::string topic = sdf->Get<std::string>(
      "topic", "/model/" + model_.Name(ecm) + "/path").first;
    z_ = sdf->Get<double>("z", 0.0).first;
    stale_s_ = sdf->Get<double>("stale_s", 0.1).first;
    path_hz_ = sdf->Get<double>("path_hz", 0.0).first;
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
        if (!wait(lock, [&] {return paths_->newest.has_value();}, info.simTime)) {return;}
      }
      if (path_hz_ > 0.0 && paths_->newest) {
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
        if (age <= stale_s_ && tick >= paths_->first_stamp) {
          if (!wait(lock, [&] {return paths_->samples.count(tick) > 0;}, info.simTime)) {return;}
        }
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

  // Shared with the callback: unsubscribing doesn't wait for one already running, so it may
  // outlive the mover.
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
    std::map<int64_t, gz::msgs::Odometry> samples;
    int64_t first_stamp = std::numeric_limits<int64_t>::max();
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

}

GZ_ADD_PLUGIN(
  ::sim::OpponentMover, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
