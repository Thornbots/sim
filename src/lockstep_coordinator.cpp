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

// Releases LockstepGate from hold point to hold point. Each chain in
// `chains` is a schedule (`<name>.period_s`, `<name>.phase_s`) and a list
// of ack groups (`<name>.acks`). A group is `a|b|...`: any one topic's newest stamp
// reaching the tick satisfies it (a frame's TX ack, or the producer's mark that it sent
// nothing); every group must. A topic prefixed `~` is counted instead: the group (all of
// its topics `~`) holds when the messages received so far reach the number of this chain's
// ticks, for a producer that answers once per tick but whose stamps are not the tick's. A topic
// suffixed `@hold` or `@tick` is satisfied only by a message stamped exactly the chain's hold (tick +
// `lag_s`, aligned) or exactly the tick, for producers that answer each tick in order: a later tick's
// mark (or the previous tick's ack) must not release this one. A topic is a std_msgs/Header, or `topic#pkg/msg/Type` for
// any message whose first field is a Header. A chain may hold `lag_s` after its tick and
// round that hold up to `align_s`; `start_s` skips earlier ticks (data that is only complete a few steps later); the
// acks still need the tick's own stamp. With `follow_acks` the ticks are a gz sensor's samples
// (scan_schedule.hpp): each follows the stamp the last one was acked with, and an ack stamped outside
// the expected step fails the run. At each hold it waits for every group, however long a
// live producer takes. A timeout is a dead or stuck producer: a missing group's publisher gone
// (immediate), or no answer within max_wait_s wall (a deadlock guard, not a speed limit). While it
// waits it repeats the release so the gate knows it is alive. Publishes counts and per-chain wall
// time held on /sim/lockstep/status (latched, each wall second). see README.md for design rationale
// With `flush_topic`/`flushed_topic`, after every hold's chains answer it publishes the hold
// time on the first and waits for the same stamp on the second (the bridge writes its queued
// UART frames, in a fixed order, at that hold). Strict startup may also wait on `readiness_topics`: one transient-local Header
// per topic with stamp 0, and gz held at zero. Nothing positive is released before
// both, within `startup_timeout_s` wall. Missing or nonzero readiness fails closed.

#include <gz/msgs/clock.pb.h>
#include <gz/msgs/time.pb.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include "sim/scan_schedule.hpp"

namespace sim
{

namespace
{
constexpr int64_t kNever = std::numeric_limits<int64_t>::min();
constexpr int64_t kFreeSec = 1000000000;  // a release this far ahead runs gz free

int64_t ns_of(const gz::msgs::Time & t) {return t.sec() * 1000000000LL + t.nsec();}

}  // namespace

class LockstepCoordinator : public rclcpp::Node
{
public:
  LockstepCoordinator()
  : Node("lockstep_coordinator")
  {
    step_ns_ = static_cast<int64_t>(declare_parameter("step_s", 0.001) * 1e9);
    strict_startup_ = declare_parameter("strict_startup", false);
    shutdown_file_ = declare_parameter("shutdown_file", std::string{});
    // Deadlock guard: a producer holds a tick for as long as its own (bounded) work takes, e.g.
    // e2e_suite between cells; on a loaded host that passed 2 s. Load must never fail a run.
    max_wait_ = std::chrono::duration<double>(declare_parameter("max_wait_s", 60.0));
    startup_timeout_ = std::chrono::duration<double>(declare_parameter("startup_timeout_s", 30.0));
    margin_ns_ = static_cast<int64_t>(declare_parameter("learn_margin_s", 0.05) * 1e9);
    // Hold at the first positive clock until processes that need it finish initialization.
    boot_hold_ns_ = static_cast<int64_t>(declare_parameter("boot_hold_s", 0.0) * 1e9);
    const auto boot_topic = declare_parameter("boot_ready_topic", std::string(""));
    if (!boot_topic.empty()) {
      if (!strict_startup_ || boot_hold_ns_ <= 0) {
        throw std::invalid_argument("boot_ready_topic needs a strict, positive boot hold");
      }
      boot_ready_sub_ = create_subscription<std_msgs::msg::Header>(
        boot_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::Header::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          boot_ready_ = rclcpp::Time(msg->stamp).nanoseconds() == boot_hold_ns_;
          cv_.notify_all();
        });
    }
    log_period_ = std::chrono::duration<double>(declare_parameter("log_period_s", 10.0));
    if (step_ns_ <= 0 || max_wait_.count() <= 0 || margin_ns_ < 0) {
      throw std::invalid_argument("lockstep needs positive step_s/max_wait_s and nonnegative margin");
    }
    for (const auto & name : declare_parameter("chains", std::vector<std::string>{})) {
      Chain c;
      c.name = name;
      c.period_ns = static_cast<int64_t>(declare_parameter(name + ".period_s", 0.0) * 1e9);
      const double phase = declare_parameter(name + ".phase_s", 0.0);
      if (c.period_ns <= 0 || phase < 0) {
        throw std::invalid_argument("lockstep chain " + name + " needs period_s > 0 and phase_s >= 0");
      }
      c.origin_ns = static_cast<int64_t>(phase * 1e9);
      const double lag = declare_parameter(name + ".lag_s", 0.0);
      const double align = declare_parameter(name + ".align_s", 0.0);
      const double start = declare_parameter(name + ".start_s", 0.0);  // first tick at or after
      if (lag < 0 || align < 0 || start < 0) {
        throw std::invalid_argument("lockstep chain " + name + " needs lag_s, align_s >= 0");
      }
      c.lag_ns = static_cast<int64_t>(lag * 1e9);
      c.start_ns = static_cast<int64_t>(start * 1e9);
      c.align_ns = std::max<int64_t>(static_cast<int64_t>(align * 1e9), step_ns_);
      for (const auto & group : declare_parameter(name + ".acks", std::vector<std::string>{})) {
        std::vector<size_t> alternatives;
        std::stringstream parts(group);
        for (std::string spec; std::getline(parts, spec, '|');) {
          if (spec.empty()) {
            throw std::invalid_argument("lockstep ack topic cannot be empty");
          }
          const bool counted = spec[0] == '~';
          if (counted) {spec.erase(0, 1);}
          const bool at_hold = spec.size() > 5 && spec.compare(spec.size() - 5, 5, "@hold") == 0;
          const bool at_tick = spec.size() > 5 && spec.compare(spec.size() - 5, 5, "@tick") == 0;
          if (counted != (alternatives.empty() ? counted : acks_[alternatives[0]]->counted)) {
            throw std::invalid_argument("lockstep ack group cannot mix counted and stamped topics");
          }
          size_t index = acks_.size();
          for (size_t i = 0; i < acks_.size(); ++i) {
            if (acks_[i]->spec == spec && acks_[i]->counted == counted) {index = i;}
          }
          if (index == acks_.size()) {
            auto a = std::make_shared<Ack>();
            a->spec = spec;
            a->counted = counted;
            a->match = at_hold ? Ack::Match::Hold : at_tick ? Ack::Match::Tick : Ack::Match::Newest;
            const auto hash = spec.find('#');
            a->topic = spec.substr(0, hash);
            if (at_hold || at_tick) {
              if (hash != std::string::npos) {
                throw std::invalid_argument("lockstep @hold/@tick apply to a Header topic only");
              }
              a->topic.erase(a->topic.size() - 5);
            }
            if (hash != std::string::npos) {a->type = spec.substr(hash + 1);}
            if (a->topic.empty()) {
              throw std::invalid_argument("lockstep ack topic cannot be empty");
            }
            acks_.push_back(a);
          }
          alternatives.push_back(index);
        }
        if (alternatives.empty()) {
          throw std::invalid_argument("lockstep ack group cannot be empty");
        }
        c.acks.push_back(alternatives);
      }
      if (c.acks.empty()) {
        throw std::invalid_argument("lockstep chain " + name + " needs an ack topic");
      }
      if (declare_parameter(name + ".follow_acks", false)) {
        if (!strict_startup_ || c.origin_ns != 0 || c.lag_ns + step_ns_ >= c.period_ns) {
          throw std::invalid_argument("lockstep chain " + name +
              ": follow_acks needs strict_startup, no phase_s and lag_s under the period");
        }
        for (const auto & group : c.acks) {
          for (size_t i : group) {
            if (acks_[i]->counted || acks_[i]->match != Ack::Match::Newest) {
              throw std::invalid_argument("lockstep chain " + name + ": follow_acks needs plain stamps");
            }
          }
        }
        c.samples.emplace(c.period_ns, c.start_ns, step_ns_);
      }
      chains_.push_back(c);
    }
    if (strict_startup_ && chains_.empty()) {
      throw std::invalid_argument("strict lockstep needs at least one chain");
    }
    const auto topics = declare_parameter("readiness_topics", std::vector<std::string>{});
    if (!topics.empty()) {
      if (!strict_startup_) {
        throw std::invalid_argument("lockstep readiness_topics needs strict_startup");
      }
      if (!std::isfinite(startup_timeout_.count()) || startup_timeout_.count() <= 0) {
        throw std::invalid_argument("lockstep startup_timeout_s must be positive and finite");
      }
      std::set<std::string> seen;
      for (const auto & topic : topics) {
        if (topic.empty()) {
          throw std::invalid_argument("lockstep readiness topics must be nonempty and unique");
        }
        const auto resolved = get_node_topics_interface()->resolve_topic_name(topic);
        if (!seen.insert(resolved).second) {
          throw std::invalid_argument("lockstep readiness topics must be nonempty and unique");
        }
        Readiness r;
        r.topic = resolved;
        readiness_.push_back(r);
      }
    }
    const auto flush_topic = declare_parameter("flush_topic", std::string(""));
    const auto flushed_topic = declare_parameter("flushed_topic", std::string(""));
    if (flush_topic.empty() != flushed_topic.empty()) {
      throw std::invalid_argument("lockstep flush_topic and flushed_topic go together");
    }
    if (!flush_topic.empty()) {
      flush_pub_ = create_publisher<std_msgs::msg::Header>(flush_topic, rclcpp::QoS(100).reliable());
      flushed_sub_ = create_subscription<std_msgs::msg::Header>(
        flushed_topic, rclcpp::QoS(100).reliable(),
        [this](std_msgs::msg::Header::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          flushed_ns_ = std::max(flushed_ns_, rclcpp::Time(m->stamp).nanoseconds());
          cv_.notify_all();
        });
    }
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "/sim/lockstep/status", rclcpp::QoS(1).reliable().transient_local());
    release_pub_ = gz_.Advertise<gz::msgs::Time>(
      declare_parameter("release_topic", std::string("/sim/lockstep/release")));
    gz_.Subscribe(declare_parameter("held_topic", std::string("/sim/lockstep/held")),
      &LockstepCoordinator::OnHeld, this);
    gz_.Subscribe(declare_parameter("timeout_topic", std::string("/sim/lockstep/timeout")),
      &LockstepCoordinator::OnGateTimeout, this);
    gz_.Subscribe(declare_parameter("clock_topic", std::string("/clock")),
      &LockstepCoordinator::OnClock, this);
    report_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {report(false);});
    wall_start_ = last_log_ = std::chrono::steady_clock::now();
    subscribe();
    subscribe_readiness();
    thread_ = std::thread([this] {run();});
    RCLCPP_INFO(get_logger(), "lockstep: %zu chains, %zu acks", chains_.size(), acks_.size());
  }

  ~LockstepCoordinator() override
  {
    stop_ = true;
    cv_.notify_all();
    if (thread_.joinable()) {thread_.join();}
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!strict_startup_) {release(kFreeSec * 1000000000LL);}
    }
    report(true);
  }

  bool failed()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return startup_failures_ > 0 || (strict_startup_ &&
      (gate_timeouts_ > 0 || hold_timeouts_ > 0 ||
      std::any_of(chains_.begin(), chains_.end(), [](const Chain & c) {return c.timeouts > 0;})));
  }

private:
  struct Ack
  {
    std::string spec, topic, type;  // type empty: std_msgs/Header
    bool counted = false;
    enum class Match {Newest, Hold, Tick} match = Match::Newest;  // exact: stamp == hold / tick
    std::set<int64_t> stamps;  // every stamp received, for the exact matches
    int64_t count = 0;
    int64_t newest_ns = kNever;
    bool published = false;  // a publisher was seen, so none left means it exited
    rclcpp::SubscriptionBase::SharedPtr sub;
  };

  struct Chain
  {
    std::string name;
    int64_t period_ns = 0, origin_ns = kNever, next_ns = kNever;
    int64_t k = 0, lag_ns = 0, align_ns = 0, want_ns = kNever, start_ns = 0;
    std::vector<std::vector<size_t>> acks;  // each group: any one satisfies
    int holds = 0, timeouts = 0;
    int64_t ticks = 0;  // ticks completed
    double wait_s = 0.0, longest_s = 0.0;  // total and longest single hold, wall
    std::optional<ScanSchedule> samples;  // follow_acks: the tick is its earliest stamp
  };

  struct Readiness
  {
    std::string topic;
    bool ready = false;
    rclcpp::SubscriptionBase::SharedPtr sub;
  };

  // A chain's k-th tick from its origin, rounded up to a step: when a ROS
  // timer started at the origin fires on a /clock that moves in steps.
  int64_t due(const Chain & c, int64_t k) const
  {
    const int64_t t = c.origin_ns + k * c.period_ns;
    return (t + step_ns_ - 1) / step_ns_ * step_ns_;
  }

  // The hold for a tick: lag_s after it, rounded up to align_s.
  int64_t hold_of(const Chain & c, int64_t want) const
  {
    const int64_t t = want + c.lag_ns;
    return (t + c.align_ns - 1) / c.align_ns * c.align_ns;
  }

  void set_next(Chain & c)
  {
    if (c.samples) {
      c.want_ns = c.samples->earliest_ns();
      c.next_ns = hold_of(c, c.want_ns);
      return;
    }
    c.want_ns = due(c, c.k);
    while (c.want_ns < c.start_ns) {c.want_ns = due(c, ++c.k);}
    c.next_ns = hold_of(c, c.want_ns);
  }

  // Move a chain's next tick past `after` (and past where gz is, plus a margin,
  // when it is first scheduled, so the release reaches gz in time).
  void schedule(Chain & c, int64_t after)
  {
    while (c.next_ns <= after) {
      ++c.k;
      set_next(c);
    }
  }

  // Caller holds mutex_ and the tick is acked. Every group must name the same sample, inside
  // its window; the next tick then follows it. Throws otherwise.
  void follow(Chain & c)
  {
    std::set<int64_t> stamps;
    for (const auto & group : c.acks) {
      int64_t newest = kNever;
      for (size_t i : group) {newest = std::max(newest, acks_[i]->newest_ns);}
      stamps.insert(newest);
    }
    for (const int64_t stamp : stamps) {
      if (stamp != *stamps.begin()) {
        throw std::runtime_error("acks name different scans, " + std::to_string(*stamps.begin()) +
                " and " + std::to_string(stamp) + " ns");
      }
    }
    c.samples->accept(*stamps.begin());
    set_next(c);
  }

  void subscribe()
  {
    for (auto & a : acks_) {
      if (a->sub) {continue;}
      std::weak_ptr<Ack> ack = a;
      if (a->type.empty()) {
        a->sub = create_subscription<std_msgs::msg::Header>(
          a->topic, rclcpp::QoS(100).reliable(),
          [this, ack](std_msgs::msg::Header::ConstSharedPtr m) {
            if (const auto consumer = ack.lock()) {
              on_ack(*consumer, rclcpp::Time(m->stamp).nanoseconds());
            }
          });
      } else {
        // Best effort matches any publisher; the stamp is the first CDR field after the
        // 4-byte encapsulation header (byte 1 of it is the endianness).
        a->sub = create_generic_subscription(
          a->topic, a->type, rclcpp::SensorDataQoS().keep_last(100),
          [this, ack](std::shared_ptr<rclcpp::SerializedMessage> m) {
            const auto & raw = m->get_rcl_serialized_message();
            if (raw.buffer_length < 12) {return;}
            const uint8_t * b = raw.buffer;
            const bool little = b[1] != 0;
            const auto word = [&](size_t at) {
                uint32_t v = 0;
                for (size_t i = 0; i < 4; ++i) {
                  v |= static_cast<uint32_t>(b[at + (little ? i : 3 - i)]) << (8 * i);
                }
                return v;
              };
            const int64_t ns = static_cast<int32_t>(word(4)) * 1000000000LL + word(8);
            if (const auto consumer = ack.lock()) {on_ack(*consumer, ns);}
          });
      }
      RCLCPP_INFO(get_logger(), "lockstep: acking on %s", a->topic.c_str());
    }
  }

  void on_ack(Ack & a, int64_t ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    a.newest_ns = std::max(a.newest_ns, ns);
    a.published = true;
    if (a.match != Ack::Match::Newest) {a.stamps.insert(ns);}
    ++a.count;
    cv_.notify_all();
  }

  // Transient-local, so a publisher that was first (latched) and one that
  // arrives later both deliver. Only a zero stamp counts as ready.
  void subscribe_readiness()
  {
    for (size_t i = 0; i < readiness_.size(); ++i) {
      readiness_[i].sub = create_subscription<std_msgs::msg::Header>(
        readiness_[i].topic, rclcpp::QoS(1).reliable().transient_local(),
        [this, i](std_msgs::msg::Header::ConstSharedPtr m) {on_readiness(i, *m);});
      RCLCPP_INFO(get_logger(), "lockstep: waiting for readiness on %s",
        readiness_[i].topic.c_str());
    }
  }

  void on_readiness(size_t i, const std_msgs::msg::Header & m)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Readiness & r = readiness_[i];
    const int64_t ns = static_cast<int64_t>(m.stamp.sec) * 1000000000LL + m.stamp.nanosec;
    if (m.stamp.sec != 0 || m.stamp.nanosec != 0) {
      readiness_error_ = "invalid readiness on " + r.topic + ": stamp " +
        std::to_string(ns) + " ns, expected 0";
      RCLCPP_ERROR(get_logger(), "lockstep: %s", readiness_error_.c_str());
    } else if (!r.ready) {
      r.ready = true;
      // Unreachable while the barrier waits for every topic; kept as a fail-closed guard.
      if (barrier_passed_) {
        readiness_error_ = "late readiness on " + r.topic + " after the startup barrier";
        RCLCPP_ERROR(get_logger(), "lockstep: %s", readiness_error_.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "lockstep: readiness on %s", r.topic.c_str());
      }
    }
    cv_.notify_all();
  }

  // Caller holds mutex_. Zero-stamped on every topic and gz held at epoch zero.
  bool barrier_open() const
  {
    return readiness_error_.empty() && held_ns_ == 0 && gz_ns_ == 0 && gate_timeouts_ == 0 &&
      std::all_of(readiness_.begin(), readiness_.end(), [](const Readiness & r) {return r.ready;});
  }

  // Caller holds mutex_. Each missing topic, space-prefixed.
  std::string missing_readiness() const
  {
    std::string missing;
    for (const auto & r : readiness_) {
      if (!r.ready) {missing += " " + r.topic;}
    }
    return missing;
  }

  // Caller holds lock. Logs, counts and records the failure; then shuts down.
  void startup_fail(const std::string & why, std::unique_lock<std::mutex> & lock)
  {
    ++startup_failures_;
    startup_error_ = why;
    RCLCPP_ERROR(get_logger(), "lockstep startup failed: %s", why.c_str());
    lock.unlock();
    report(true);
    rclcpp::shutdown();
  }

  void OnHeld(const gz::msgs::Time & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    held_ns_ = std::max(held_ns_, ns_of(msg));
    gz_ns_ = std::max(gz_ns_, held_ns_);
    cv_.notify_all();
  }

  void OnGateTimeout(const gz::msgs::Time & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++gate_timeouts_;
    RCLCPP_ERROR(get_logger(), "lockstep: gate timeout at %.3f s", ns_of(msg) * 1e-9);
    cv_.notify_all();
  }

  void OnClock(const gz::msgs::Clock & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gz_ns_ = std::max(gz_ns_, ns_of(msg.sim()));
    cv_.notify_all();
  }

  void release(int64_t ns)
  {
    gz::msgs::Time msg;
    msg.set_sec(ns / 1000000000);
    msg.set_nsec(ns % 1000000000);
    release_pub_.Publish(msg);
    released_ns_ = ns;
  }

  // True once `sub` had a publisher and has none left: its producer exited.
  static bool gone(const rclcpp::SubscriptionBase & sub, bool & published)
  {
    const bool any = sub.get_publisher_count() > 0;
    published = published || any;
    return published && !any;
  }

  enum class Waited {Done, Gone, Stalled, Stopped};

  bool stopping() const {return stop_ || !rclcpp::ok();}

  // The launch leader writes this before signaling any producer or the coordinator.
  bool shutdown_requested() const
  {
    if (stopping()) {return true;}
    std::error_code error;
    if (!shutdown_file_.empty() && std::filesystem::exists(shutdown_file_, error)) {
      RCLCPP_INFO(get_logger(), "lockstep: stopping on launch shutdown");
      return true;
    }
    return false;
  }

  // Wait on cv_ for pred. Gone as soon as `dead` says the producer exited; Stalled only after
  // max_wait_ (the deadlock guard). Re-sends the current release every 100 ms meanwhile.
  template<typename Pred, typename Dead>
  Waited wait(std::unique_lock<std::mutex> & lock, Pred pred, Dead dead)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(max_wait_);
    while (true) {
      if (stopping()) {return Waited::Stopped;}
      if (pred()) {return Waited::Done;}
      const bool producer_gone = dead();
      const auto now = std::chrono::steady_clock::now();
      if (producer_gone || now >= deadline) {
        if (shutdown_requested()) {return Waited::Stopped;}
        return producer_gone ? Waited::Gone : Waited::Stalled;
      }
      cv_.wait_until(lock, std::min(deadline, now + std::chrono::milliseconds(100)));
      if (released_ns_ != kNever && !pred()) {release(released_ns_);}
    }
  }
  template<typename Pred>
  Waited wait(std::unique_lock<std::mutex> & lock, Pred pred)
  {
    return wait(lock, pred, [] {return false;});
  }

  void run()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const auto fail = [&] {
        lock.unlock();
        report(true);
        rclcpp::shutdown();
      };
    bool free = true;
    if (strict_startup_) {
      for (auto & c : chains_) {
        set_next(c);
        // A gate held at zero needs a positive release before firmware can tick.
        while (c.want_ns <= 0) {++c.k; set_next(c);}
      }
      free = false;
    }
    if (!readiness_.empty()) {
      // Wall-clock bound only: gz stays at zero, so no scored physics is paced by it.
      const auto end = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(startup_timeout_);
      while (!stop_ && rclcpp::ok() && !barrier_open()) {
        if (!readiness_error_.empty()) {startup_fail(readiness_error_, lock); return;}
        if (gate_timeouts_ > 0) {startup_fail("gate timed out before readiness", lock); return;}
        if (held_ns_ > 0 || gz_ns_ > 0) {
          startup_fail("gz advanced before the readiness barrier", lock);
          return;
        }
        if (std::chrono::steady_clock::now() >= end) {
          std::string why = "startup timeout after " + std::to_string(startup_timeout_.count()) +
            " s wall;";
          const std::string missing = missing_readiness();
          if (!missing.empty()) {why += " missing readiness on" + missing + ";";}
          if (held_ns_ != 0) {why += " gz not held at epoch zero;";}
          startup_fail(why, lock);
          return;
        }
        cv_.wait_until(lock, std::min(end,
          std::chrono::steady_clock::now() + std::chrono::milliseconds(10)));
      }
      if (stop_ || !rclcpp::ok()) {return;}
      barrier_passed_ = true;
      RCLCPP_INFO(get_logger(), "lockstep startup: %zu readiness topics and epoch zero held; "
        "first release follows", readiness_.size());
    }
    if (flush_pub_) {
      const auto deadline = std::chrono::steady_clock::now() + startup_timeout_;
      while (!stop_ && (flush_pub_->get_subscription_count() == 0 ||
        flushed_sub_->get_publisher_count() == 0))
      {
        if (std::chrono::steady_clock::now() >= deadline) {
          startup_fail("no UART flush endpoint in the bridge", lock);
          return;
        }
        cv_.wait_for(lock, std::chrono::milliseconds(10));
      }
    }
    if (strict_startup_ && boot_hold_ns_ > 0) {
      release(boot_hold_ns_);
      const auto held = wait(lock, [&] {return held_ns_ >= boot_hold_ns_;});
      if (held == Waited::Stopped) {return;}
      if (held != Waited::Done || held_ns_ != boot_hold_ns_) {
        startup_fail("gz did not hold at the boot hold " + std::to_string(boot_hold_ns_) +
          " ns", lock);
        return;
      }
      if (boot_ready_sub_) {
        const auto ready = wait(lock, [&] {return boot_ready_;});
        if (ready == Waited::Stopped) {return;}
        if (ready != Waited::Done) {
          startup_fail(std::string("missing boot readiness on ") +
            boot_ready_sub_->get_topic_name(), lock);
          return;
        }
        RCLCPP_INFO(get_logger(), "lockstep: boot ready at %.3f s on %s",
          boot_hold_ns_ * 1e-9, boot_ready_sub_->get_topic_name());
      }
    }
    while (!stop_ && rclcpp::ok()) {
      if (!readiness_error_.empty()) {startup_fail(readiness_error_, lock); return;}
      // Startup runs free until every consumer has answered once. Arrival
      // never sets timer phase: the MCB constructs its timer at sim zero.
      if (!strict_startup_ && std::any_of(acks_.begin(), acks_.end(),
          [](const auto & a) {return a->newest_ns == kNever;})) {
        if (released_ns_ == kNever) {release(kFreeSec * 1000000000LL);}
        cv_.wait_for(lock, std::chrono::milliseconds(10));
        continue;
      }
      for (auto & c : chains_) {
        if (c.origin_ns != kNever && c.next_ns == kNever) {
          set_next(c);
        }
        if (c.origin_ns != kNever && free) {
          schedule(c, gz_ns_ + margin_ns_);
        }
      }
      int64_t hold = std::numeric_limits<int64_t>::max();
      for (const auto & c : chains_) {
        if (c.origin_ns != kNever) {hold = std::min(hold, c.next_ns);}
      }
      if (hold == std::numeric_limits<int64_t>::max()) {
        if (!free || released_ns_ == kNever) {release(kFreeSec * 1000000000LL);}
        free = true;
        cv_.wait_for(lock, std::chrono::milliseconds(10));
        continue;
      }
      free = false;
      const auto t0 = std::chrono::steady_clock::now();
      if (hold > released_ns_ || released_ns_ >= kFreeSec * 1000000000LL) {release(hold);}
      // Repeat the first bounded release until discovery has delivered it.
      const auto deadline = std::chrono::steady_clock::now() + max_wait_;
      while (strict_startup_ && held_ns_ < hold && !stopping() &&
        readiness_error_.empty() &&
        std::chrono::steady_clock::now() < deadline)
      {
        release(hold);
        cv_.wait_for(lock, std::chrono::milliseconds(10));
      }
      if (!readiness_error_.empty()) {startup_fail(readiness_error_, lock); return;}
      const bool reached = strict_startup_ ? held_ns_ >= hold :
        wait(lock, [&] {return held_ns_ >= hold;}) == Waited::Done;
      if (!reached) {
        if (shutdown_requested()) {break;}
        // A gate timeout already ran gz free; otherwise gz is slow or gone.
        ++hold_timeouts_;
        RCLCPP_ERROR(get_logger(), "lockstep timeout: gz not held at %.3f s after %.1f s wall",
          hold * 1e-9, max_wait_.count());
        if (strict_startup_) {fail(); return;}
        free = true;
        continue;
      }
      gz_wait_s_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      const int64_t at = held_ns_;
      if (at != hold) {
        ++hold_timeouts_;
        RCLCPP_ERROR(get_logger(), "lockstep timeout: gz overshot hold %.3f s to %.3f s",
          hold * 1e-9, at * 1e-9);
        if (strict_startup_) {fail(); return;}
      }
      for (auto & c : chains_) {
        if (c.origin_ns == kNever || c.next_ns > at) {continue;}
        const int64_t tick = c.want_ns;
        const auto satisfied = [&](const std::vector<size_t> & group) {
            if (acks_[group[0]]->counted) {
              int64_t total = 0;
              for (size_t i : group) {total += acks_[i]->count;}
              return total >= c.ticks + 1;
            }
            return std::any_of(group.begin(), group.end(),
                [&](size_t i) {
                  const auto & a = *acks_[i];
                  if (a.match == Ack::Match::Newest) {return a.newest_ns >= tick;}
                  return a.stamps.count(a.match == Ack::Match::Hold ? hold_of(c, tick) : tick) > 0;
                });
          };
        // Alternatives are stages of one pipeline (e.g. bridge ack | tracker's none-mark): once
        // any of them has exited, the tick cannot be answered. Names the first such topic.
        std::string exited;
        const auto group_gone = [&](const std::vector<size_t> & group) {
            for (size_t i : group) {
              if (gone(*acks_[i]->sub, acks_[i]->published)) {
                exited = acks_[i]->topic;
                return true;
              }
            }
            return false;
          };
        // A followed sample just short of the tick: accept() below names it and fails the run.
        const auto too_early = [&]() -> std::optional<int64_t> {
            if (!c.samples) {return std::nullopt;}
            for (const auto & group : c.acks) {
              for (size_t i : group) {
                if (c.samples->too_early(acks_[i]->newest_ns)) {return acks_[i]->newest_ns;}
              }
            }
            return std::nullopt;
          };
        const auto t1 = std::chrono::steady_clock::now();
        const Waited result = wait(lock, [&] {
              return !readiness_error_.empty() || too_early() ||
              std::all_of(c.acks.begin(), c.acks.end(), satisfied);
            }, [&] {
              for (const auto & group : c.acks) {
                if (!satisfied(group) && group_gone(group)) {return true;}
              }
              return false;
            });
        if (result == Waited::Stopped) {return;}
        if (!readiness_error_.empty()) {startup_fail(readiness_error_, lock); return;}
        const double held = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t1).count();
        c.wait_s += held;
        c.longest_s = std::max(c.longest_s, held);
        ++c.holds;
        if (result != Waited::Done) {
          ++c.timeouts;
          std::string missing;
          for (const auto & group : c.acks) {
            if (satisfied(group)) {continue;}
            missing += " ";
            for (size_t j = 0; j < group.size(); ++j) {
              missing += (j ? "|" : "") + acks_[group[j]]->topic;
            }
          }
          if (result == Waited::Gone) {
            RCLCPP_ERROR(get_logger(), "lockstep timeout: %s at %.3f s, no ack on%s: "
              "producer exited (no publisher left on %s)", c.name.c_str(), tick * 1e-9,
              missing.c_str(), exited.c_str());
          } else {
            RCLCPP_ERROR(get_logger(), "lockstep timeout: %s at %.3f s, no ack on%s after %.1f s "
              "wall with a live publisher: producer stuck", c.name.c_str(), tick * 1e-9,
              missing.c_str(), max_wait_.count());
          }
          if (strict_startup_) {fail(); return;}
        }
        ++c.ticks;
        if (c.samples) {
          try {
            if (const auto stamp = too_early()) {c.samples->accept(*stamp);}
            follow(c);
          } catch (const std::exception & error) {
            ++c.timeouts;
            RCLCPP_ERROR(get_logger(), "lockstep timeout: %s at %.3f s: %s", c.name.c_str(),
              tick * 1e-9, error.what());
            fail();
            return;
          }
        } else {
          schedule(c, at);
        }
      }
      if (flush_pub_) {
        std_msgs::msg::Header flush;
        flush.stamp = rclcpp::Time(at);
        flush_pub_->publish(flush);
        const auto t2 = std::chrono::steady_clock::now();
        const Waited flushed = wait(lock, [&] {return flushed_ns_ >= at;},
            [&] {return gone(*flushed_sub_, flush_published_);});
        flush_wait_s_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - t2).count();
        if (flushed == Waited::Stopped) {break;}
        if (flushed != Waited::Done) {
          ++hold_timeouts_;
          RCLCPP_ERROR(get_logger(), "lockstep timeout: no UART flush at %.3f s on %s: %s",
            at * 1e-9, flushed_sub_->get_topic_name(),
            flushed == Waited::Gone ? "bridge exited" : "bridge stuck");
          if (strict_startup_) {fail(); return;}
        }
      }
      ++holds_;
    }
  }

  void report(bool final)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double wall = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - wall_start_).count();
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "lockstep";
    int timeouts = gate_timeouts_ + hold_timeouts_ + startup_failures_;
    auto kv = [&](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue p;
        p.key = k;
        p.value = v;
        s.values.push_back(p);
      };
    std::ostringstream line;
    line.precision(3);
    for (const auto & c : chains_) {
      timeouts += c.timeouts;
      kv("chain." + c.name + ".holds", std::to_string(c.holds));
      kv("chain." + c.name + ".wait_s", std::to_string(c.wait_s));
      kv("chain." + c.name + ".timeouts", std::to_string(c.timeouts));
      kv("chain." + c.name + ".longest_s", std::to_string(c.longest_s));
      line << " " << c.name << " " << c.wait_s << " s";
    }
    const double sim_s = std::max<int64_t>(gz_ns_, 0) * 1e-9;
    kv("sim_s", std::to_string(sim_s));
    kv("wall_s", std::to_string(wall));
    kv("holds", std::to_string(holds_));
    kv("gz_step_wait_s", std::to_string(gz_wait_s_));
    kv("flush_wait_s", std::to_string(flush_wait_s_));
    kv("gate_timeouts", std::to_string(gate_timeouts_));
    kv("hold_timeouts", std::to_string(hold_timeouts_));
    if (!readiness_.empty()) {
      size_t ready = 0;
      for (const auto & r : readiness_) {ready += r.ready;}
      kv("readiness", std::to_string(ready) + "/" + std::to_string(readiness_.size()));
      kv("readiness.missing", missing_readiness());
      kv("readiness.error", readiness_error_);
      kv("startup_failures", std::to_string(startup_failures_));
      kv("startup_error", startup_error_);
    }
    kv("timeouts", std::to_string(timeouts));
    s.level = timeouts ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
      diagnostic_msgs::msg::DiagnosticStatus::OK;
    s.message = startup_error_.empty() ? std::to_string(timeouts) + " lockstep timeouts" :
      "lockstep startup failed: " + startup_error_;
    if (rclcpp::ok()) {status_pub_->publish(s);}
    const auto now = std::chrono::steady_clock::now();
    if (!final && now - last_log_ < log_period_) {return;}
    last_log_ = now;
    RCLCPP_INFO(get_logger(), "lockstep%s: sim %.1f s in %.1f s wall, %d holds (%.0f/sim s), "
      "%d timeouts; wall held: gz %.2f s,%s", final ? " (final)" : "", sim_s, wall, holds_,
      sim_s > 0 ? holds_ / sim_s : 0.0, timeouts, gz_wait_s_, line.str().c_str());
  }

  gz::transport::Node::Publisher release_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::vector<std::shared_ptr<Ack>> acks_;
  std::vector<Chain> chains_;
  std::vector<Readiness> readiness_;  // fixed after the constructor; indexed by callbacks
  std::chrono::duration<double> startup_timeout_{30.0};
  std::string readiness_error_, startup_error_;  // guarded by mutex_
  std::string shutdown_file_;
  bool barrier_passed_ = false;  // guarded by mutex_
  int startup_failures_ = 0;     // guarded by mutex_
  int64_t step_ns_ = 1000000, margin_ns_ = 50000000, boot_hold_ns_ = 0;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr boot_ready_sub_;
  bool boot_ready_ = false;
  std::chrono::duration<double> max_wait_{2.0};
  std::chrono::duration<double> log_period_{10.0};
  std::chrono::steady_clock::time_point wall_start_, last_log_;
  std::mutex mutex_;  // acks, gz callbacks and the release loop
  std::condition_variable cv_;
  int64_t held_ns_ = kNever, gz_ns_ = 0, released_ns_ = kNever;
  int holds_ = 0, gate_timeouts_ = 0, hold_timeouts_ = 0;
  double gz_wait_s_ = 0.0, flush_wait_s_ = 0.0;
  int64_t flushed_ns_ = kNever;
  bool flush_published_ = false;  // guarded by mutex_
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr flush_pub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr flushed_sub_;
  std::atomic<bool> stop_{false};
  bool strict_startup_ = false;
  std::thread thread_;
  // Destroy transport callbacks before the state they access.
  gz::transport::Node gz_;
};

}  // namespace sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto coordinator = std::make_shared<sim::LockstepCoordinator>();
    rclcpp::spin(coordinator);
    const bool failed = coordinator->failed();
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return failed ? 1 : 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("lockstep_coordinator"), "%s", error.what());
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
}
