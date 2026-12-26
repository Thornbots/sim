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

#include "sim/e2e_harness.hpp"
#include "sim/e2e_test_core.hpp"
#include "sim/process.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>

namespace sim::e2e {
#ifdef __linux__
TEST(E2EDisplay, DirectInvocationUsesTheLaunchDisplayProbe)
{
  const std::vector<std::string> no_display{"env", "-u", "DISPLAY", "-u", "WAYLAND_DISPLAY"};
  auto probe = no_display;
  probe.push_back(SIM_DISPLAY_PROBE);
  ASSERT_EQ(sim::capture(probe), "DISPLAY is unset\n");

  auto direct = no_display;
  direct.insert(direct.end(), {SIM_E2E_EXECUTABLE, "--gtest_list_tests"});
  const auto output = sim::capture(direct);
  EXPECT_EQ(output.find("DISPLAY is unset: no gz or rviz2 windows."), 0u);
  EXPECT_NE(output.find("Cells/E2ESuite"), std::string::npos);
}
#endif

// sync_referee blocks on the tick for the MCB's reply: a lost reply costs
// referee_wait_s_, three in a row fail the run, any reply resets the count.
class ScorerRefereeTest : public ::testing::Test {
protected:
  using Service = rcl_interfaces::srv::SetParameters;
  using Header = std::shared_ptr<rmw_request_id_t>;
  using Request = std::shared_ptr<Service::Request>;
  enum class Reply { kAccept, kReject, kLose };
  void SetUp() override {
    rclcpp::init(0, nullptr);
    server_ = std::make_shared<rclcpp::Node>(
        "referee_test_server", rclcpp::NodeOptions().start_parameter_services(false));
    service_ = server_->create_service<Service>("/mcb_emulator/set_parameters",
        [this](Header header, Request request) {
          Reply action = Reply::kAccept;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back(request);
            if (!script_.empty()) {
              action = script_.front();
              script_.pop_front();
            }
          }
          if (action == Reply::kLose)
            return;
          Service::Response response;
          for (size_t i = 0; i < request->parameters.size(); ++i) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = action == Reply::kAccept;
            result.reason = result.successful ? "" : "injected rejection";
            response.results.push_back(result);
          }
          service_->send_response(*header, response);
        });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(server_);
    server_thread_ = std::thread([this] { executor_->spin(); });
    scorer_ = std::make_shared<Scorer>("mcb_drive", "/tmp/referee_test_shots.jsonl");
    scorer_->referee_wait_s_ = 0.2;
    ASSERT_TRUE(scorer_->referee_client_->wait_for_service(std::chrono::seconds(5)));
  }
  void TearDown() override {
    executor_->cancel();
    server_thread_.join();
    scorer_.reset();
    executor_.reset();
    service_.reset();
    server_.reset();
    rclcpp::shutdown();
  }
  void script(std::deque<Reply> replies) {
    std::lock_guard<std::mutex> lock(mutex_);
    script_ = std::move(replies);
  }
  size_t received() {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_.size();
  }
  rclcpp::Parameter parameter(size_t index, const std::string &name) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto &p : requests_.at(index)->parameters)
      if (p.name == name) return rclcpp::Parameter::from_parameter_msg(p);
    throw std::runtime_error("missing parameter " + name);
  }
  void tick() { scorer_->sync_referee(); }
  int timeouts() { return scorer_->referee_timeouts_; }
  size_t prune() { return scorer_->referee_client_->prune_pending_requests(); }
  void launch(double t) {
    scorer_->physical_shot_times.push_back(t);
    scorer_->pending_.push_back({"mcb", t});
  }
  void score_at(double now) {
    scorer_->unacked_ns_ = static_cast<int64_t>(now * 1e9);
    scorer_->fire_tick();
  }
  size_t unscored() { return scorer_->pending_.size(); }
  // Model, root and head at identity orientation, sampled over [from, to].
  void truth(const std::string &name, double x, double from, double to) {
    for (int i = 0; from + .01 * i <= to; ++i) {
      const double t = from + .01 * i;
      gz::msgs::Pose_V msg;
      for (const auto *part : {"", "::root", "::head_pitch"}) {
        auto *pose = msg.add_pose();
        pose->set_name(name + part);
        pose->mutable_orientation()->set_w(1);
        if (!*part) {
          pose->mutable_position()->set_x(x);
          pose->mutable_header()->mutable_stamp()->set_sec(static_cast<int>(t));
          pose->mutable_header()->mutable_stamp()->set_nsec(
              static_cast<int>((t - static_cast<int>(t)) * 1e9));
        }
      }
      scorer_->histories.at(name)->add(name, msg);
    }
  }
  void gimbal_setpoint(double t, double yaw, double pitch) {
    scorer_->gimbal_setpoints_.push_back({t, {yaw, pitch}});
  }
  // The TargetState the MCB held from `t`, in an odom frame that equals gz's world.
  void held_state(double t, double x, double y) {
    geometry_msgs::msg::TransformStamped odom;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "root";
    odom.transform.rotation.w = 1;
    scorer_->tf.setTransform(odom, "test", true);
    dji_serial_bridge::msg::TargetState state;
    state.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9));
    state.valid = true;
    state.center.x = x;
    state.center.y = y;
    state.radius = {.3F, .24F};
    scorer_->state_history_.push_back(state);
  }
  Json breakdown(double t) {
    return scorer_->miss_breakdown(t, Vec{0, 0, 0}, Vec{combat::kMuzzleSpeed, 0, 0}, t + .3);
  }
  std::mutex mutex_;
  std::deque<Reply> script_;
  rclcpp::Node::SharedPtr server_;
  rclcpp::Service<Service>::SharedPtr service_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread server_thread_;
  std::shared_ptr<Scorer> scorer_;
  std::vector<Request> requests_;
};

TEST_F(ScorerRefereeTest, LauncherExitWaitsForLateTruthAndIsNeverDropped) {
  launch(10.);
  score_at(10.6);  // no truth yet
  EXPECT_EQ(unscored(), 1U);
  EXPECT_TRUE(scorer_->shots.at("mcb").empty());

  truth("sentry", 0., 9.9, 10.7);
  score_at(10.7);  // sentry truth only: still unjudgeable
  EXPECT_EQ(unscored(), 1U);

  truth("opponent_0", 3., 9.9, 10.7);
  score_at(10.8);
  EXPECT_EQ(unscored(), 0U);
  EXPECT_EQ(scorer_->shots.at("mcb").size(), scorer_->physical_shot_times.size());

  launch(20.);  // truth never arrives: the drive's count check must see the gap
  score_at(25.);
  EXPECT_EQ(unscored(), 1U);
  EXPECT_LT(scorer_->shots.at("mcb").size(), scorer_->physical_shot_times.size());
}

// diagnosis() on what the scorer really writes: it once read fields nothing wrote.
TEST_F(ScorerRefereeTest, DiagnosisBlamesTheGimbalFromAScoredShot) {
  const auto scored = [this](double t) {
    truth("sentry", 0., t - .1, t + .7);
    truth("opponent_0", 3., t - .1, t + .7);
    launch(t);
    score_at(t + .8);
    return scorer_->shots.at("mcb").back();
  };
  const auto unmeasured = scored(10.);  // the board backend publishes no setpoint
  EXPECT_TRUE(diagnosis({}, "spin", {unmeasured}).is_null());
  const auto hops = unmeasured_hops({}, "spin", {unmeasured});
  EXPECT_NE(std::find(hops.begin(), hops.end(), "gimbal"), hops.end());

  gimbal_setpoint(19.99, 5 * cv_bench::kPi / 180, 0.);
  const auto lagging = scored(20.);
  EXPECT_NEAR(lagging.at("gimbal_yaw_error_deg").get<double>(), 5., 1e-6);
  ASSERT_TRUE(diagnosis({}, "spin", {lagging}).is_string());
  EXPECT_EQ(diagnosis({}, "spin", {lagging}).get<std::string>().find("MCB/gimbal"), 0U);
}

TEST_F(ScorerRefereeTest, DiagnosisBlamesTheTrackerFromAMissBreakdown) {
  truth("sentry", 0., 9.9, 10.7);
  truth("opponent_0", 3., 9.9, 10.7);
  held_state(9.99, 3., .4);
  const Json shot{{"miss_breakdown", breakdown(10.)}};
  ASSERT_TRUE(shot.at("miss_breakdown").contains("tracker")) << shot.dump();
  ASSERT_TRUE(diagnosis({}, "spin", {shot}).is_string()) << shot.dump();
  EXPECT_EQ(diagnosis({}, "spin", {shot}).get<std::string>().find("target_tracker"), 0U);
}

TEST_F(ScorerRefereeTest, LostReplyRetriesCurrentState) {
  script({Reply::kLose, Reply::kAccept});
  tick();  // lost: waits referee_wait_s_, counts, sends nothing more
  EXPECT_EQ(received(), 1U);
  EXPECT_EQ(timeouts(), 1);
  EXPECT_EQ(parameter(0, "drive").as_string(), "stop");

  // The desired state changed meanwhile; the retry carries the current one.
  scorer_->match_start = 0.;
  scorer_->center_time = 0.;
  scorer_->hurt_armor_id = 3;
  scorer_->referee = std::make_unique<combat::Referee>(
      std::vector<std::pair<std::string, std::string>>{
        {"sentry", "blue"}, {"opponent_0", "red"}});
  combat::Impact hit;
  hit.victim = "sentry";
  hit.eligible = true;
  ASSERT_TRUE(scorer_->referee->apply("opponent_0", 0., hit).credited);
  EXPECT_NO_THROW(tick());
  ASSERT_EQ(received(), 2U);
  EXPECT_EQ(timeouts(), 0);
  EXPECT_EQ(parameter(1, "drive").as_string(), "simple");
  EXPECT_TRUE(parameter(1, "auto_fire").as_bool());
  EXPECT_EQ(parameter(1, "hurt_armor_id").as_int(), 3);
  EXPECT_EQ(parameter(1, "current_hp").as_int(), 380);
  EXPECT_EQ(prune(), 0U);  // the lost request was removed
}

TEST_F(ScorerRefereeTest, ThreeConsecutiveLostRepliesFailAndCleanUp) {
  script({Reply::kLose, Reply::kLose, Reply::kLose});
  tick();
  tick();
  try {
    tick();
    FAIL() << "expected bounded failure";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("timed out 3 times"), std::string::npos);
  }
  EXPECT_EQ(prune(), 0U);
}

TEST_F(ScorerRefereeTest, SuccessfulReplyResetsConsecutiveTimeoutLimit) {
  script({Reply::kLose, Reply::kLose, Reply::kAccept, Reply::kLose});
  tick();
  tick();
  EXPECT_EQ(timeouts(), 2);
  tick();
  EXPECT_EQ(timeouts(), 0);
  EXPECT_NO_THROW(tick());
  EXPECT_EQ(timeouts(), 1);
}

TEST_F(ScorerRefereeTest, ParameterRejectionIncludesServerReason) {
  script({Reply::kReject});
  try {
    tick();
    FAIL() << "expected rejection";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("injected rejection"), std::string::npos);
  }
}

TEST(MatchScoring, CreditsAndEligibleContactsUseSeparateCounts) {
  const Json miss = {{"enemy_hit", false}, {"valid_enemy_panel_contact", false},
    {"friendly_intersection", false}, {"defeated_robot_contact", false},
    {"after_all_opponents_defeated", false}};
  Json contact = miss;
  contact["valid_enemy_panel_contact"] = true;
  Json credit = contact;
  credit["enemy_hit"] = true;
  Json friendly = miss;
  friendly["friendly_intersection"] = true;
  friendly["shooter"] = "opponent_1";
  Json defeated = miss;
  defeated["defeated_robot_contact"] = true;
  Json after_defeat = defeated;
  after_defeat["after_all_opponents_defeated"] = true;

  const auto counts = match_shot_counts({miss, contact, credit, friendly, defeated, after_defeat});
  EXPECT_EQ(counts.at("shots"), 6);
  EXPECT_EQ(counts.at("referee_credited_hits"), 1);
  EXPECT_EQ(counts.at("valid_enemy_panel_contacts"), 2);
  EXPECT_EQ(counts.at("friendly_contacts"), 1);
  EXPECT_EQ(counts.at("defeated_robot_contacts"), 2);
  EXPECT_EQ(counts.at("shots_after_all_opponents_defeated"), 1);
  EXPECT_EQ(counts.at("accuracy_attempts"), 4);
  EXPECT_EQ(counts.at("valid_enemy_panel_contact_rate"), .5);
  EXPECT_TRUE(match_shot_counts({after_defeat}).at("valid_enemy_panel_contact_rate").is_null());
}
} // namespace sim::e2e

namespace sim::e2e {
// E27 R42: a robot may not obscure its own armor. Shots at every ghost panel
// from across its +-45 degree exposure must strike that panel, not the hull.
TEST(GhostHull, ExposesEveryArmorPanel) {
  const auto offsets = urdf_offsets();
  const auto share = ament_index_cpp::get_package_share_directory("sim");
  const combat::ShotResolver resolver(
      {}, combat::load_stl(share + "/urdf/sentry_v2/meshes/collision/root.stl"),
      offsets.armors);
  const combat::Histories ghost{{"opponent_0", [](double) {
    return std::optional<Eigen::Matrix4d>(Eigen::Matrix4d::Identity());
  }}};
  for (size_t k = 0; k < offsets.armors.size(); ++k) {
    const Eigen::Matrix4d &panel = offsets.armors[k];
    const Vec normal = panel.block<3, 1>(0, 0), width = panel.block<3, 1>(0, 1),
              up = panel.block<3, 1>(0, 2);
    const double yaw = std::atan2(normal.y(), normal.x());
    for (int azimuth = -45; azimuth <= 45; azimuth += 15) {
      const double a = yaw + azimuth * cv_bench::kPi / 180;
      const Vec toward{std::cos(a), std::sin(a), 0};
      for (double u : {-.05, 0., .05}) {
        for (double v : {-.04, 0., .04}) {
          const Vec target = panel.block<3, 1>(0, 3) + u * width + v * up;
          const auto impact = resolver.resolve(
              "sentry", target + .3 * toward, -toward, 0, ghost);
          EXPECT_EQ(impact.impact, "panel") << "armor " << k << " azimuth " << azimuth
                                            << " at " << u << ", " << v;
          EXPECT_EQ(impact.panel.value_or(-1), static_cast<int>(k));
        }
      }
    }
  }
}
}  // namespace sim::e2e
