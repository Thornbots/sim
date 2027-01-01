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

#include "sim/cv_bench.hpp"
#include "sim/cv_head_aim_core.hpp"
#include "sim/cv_model_constants.hpp"
#include "sim/cv_suite_options.hpp"
#include "sim/e2e_test_core.hpp"
#include "sim/estimation_limits_data.hpp"
#include <filesystem>
#include <fstream>
#include <functional>
#include <gtest/gtest.h>
#include <map>
#include <optional>
#include <regex>
#include <tinyxml2.h>
#include <tuple>
namespace cb = sim::cv_bench;
struct XYZ {
  double x, y, z;
};
struct State {
  XYZ center{3, .5, .3}, velocity{0, 2, 0};
  double yaw = .4, yaw_rate = 9;
  std::array<double, 2> radius{.30, .24}, z_offset{.045, -.045};
};
const cb::Truth truth{0, {3, .5, .3}, {0, 2, 0}, .4, 9};
cb::Json errors(const State &s) {
  return cb::state_errors(s, truth, .09, {.3, .24}, {0, 0});
}
TEST(EstimationMetrics, TruthScoresZero) {
  const auto zero = errors(State());
  for (const auto &e : zero.items())
    EXPECT_LT(e.value().get<double>(), 1e-9);
}
TEST(EstimationMetrics, TrackingAnotherPanel) {
  State s;
  s.yaw += cb::kQuarterTurn;
  s.radius = {.24, .3};
  s.z_offset = {-.045, .045};
  const auto other = errors(s);
  for (const auto &e : other.items())
    EXPECT_LT(e.value().get<double>(), 1e-9);
  s = State();
  s.yaw -= cb::kPi;
  EXPECT_LT(errors(s)["panel_m"].get<double>(), 1e-9);
}
TEST(EstimationMetrics, OwnUnits) {
  State s;
  s.center.x = 3.05;
  s.velocity.y = 2.3;
  s.yaw = .45;
  s.yaw_rate = 8;
  auto e = errors(s);
  EXPECT_DOUBLE_EQ(e["center_m"].get<double>(), .05);
  EXPECT_NEAR(e["center_along_m"].get<double>(), .05 * 3 / std::hypot(3, .5),
              5e-6);
  EXPECT_NEAR(e["center_across_m"].get<double>(), .05 * .5 / std::hypot(3, .5),
              5e-6);
  EXPECT_DOUBLE_EQ(e["velocity_m_s"].get<double>(), .3);
  EXPECT_DOUBLE_EQ(e["yaw_rad"].get<double>(), .05);
  EXPECT_DOUBLE_EQ(e["yaw_rate_rad_s"].get<double>(), 1);
  EXPECT_GT(e["panel_m"].get<double>(), .05);
}
TEST(EstimationMetrics, SwappedPairs) {
  State s;
  s.yaw += cb::kQuarterTurn;
  auto e = errors(s);
  EXPECT_DOUBLE_EQ(e["radius_m"].get<double>(), .06);
  EXPECT_DOUBLE_EQ(e["z_offset_m"].get<double>(), .09);
}
std::vector<cb::Json> records(const std::vector<double> &es) {
  std::vector<cb::Json> out;
  for (size_t i = 0; i < es.size(); ++i) {
    cb::Json r = {{"t", i * .1}, {"valid", true}, {"age_on_arrival_s", .01}};
    for (const auto &k : cb::metrics)
      r[k] = es[i];
    out.push_back(r);
  }
  return out;
}
TEST(EstimationMetrics, Convergence) {
  auto summary =
      cb::summarize_case(records({.2, .01, .2, .01, .01, .01}), 0, .3);
  EXPECT_DOUBLE_EQ(summary["converge_s"].get<double>(), .3);
  EXPECT_EQ(summary["steady_states"].get<int>(), 3);
}
TEST(EstimationMetrics, NeverConverges) {
  EXPECT_TRUE(
      cb::summarize_case(records({.2, .2}), 0, 0)["converge_s"].is_null());
}
TEST(EstimationMetrics, SettlingBoundaryUsesLoggedPrecision) {
  auto samples = records({.01});
  samples[0]["t"] = 1.7;
  const auto summary = cb::summarize_case(samples, .7, 1.);
  EXPECT_EQ(summary["steady_states"].get<int>(), 1);
}
TEST(EstimationMetrics, CellAxes) {
  EXPECT_EQ(cb::cell_id("flat", 0, "lateral", 0),
            "flat-stationary-lateral-shooter0");
  EXPECT_EQ(cb::cell_id("flat", 0, "lateral", 0, false, 0, 45),
            "flat-stationary45-lateral-shooter0");
  EXPECT_EQ(cb::cell_id("staggered", 2, "radial", 1, true, .03),
            "staggered-speed2-radial-shooter1-blackout-camlat0.03");
  EXPECT_EQ(cb::cell_id("flat", 1, "lateral", 0, false, 0, 0, 9),
            "flat-speed1-lateral-shooter0-chassis9");
}
TEST(EstimationMetrics, FacingPanel) {
  State s;
  s.center = {3, 0, .3};
  s.velocity = {0, 0, 0};
  s.yaw = s.yaw_rate = 0;
  s.radius = {.3, .2};
  s.z_offset = {0, 0};
  cb::Truth t{0, {3, 0, .3}, {0, 0, 0}, 0, 0};
  auto e = cb::state_errors(s, t, 0, {.3, .24}, {0, 0});
  EXPECT_LT(e["facing_panel_m"].get<double>(), 1e-9);
  EXPECT_GT(e["panel_m"].get<double>(), .01);
  s.radius = {.28, .24};
  EXPECT_DOUBLE_EQ(
      cb::state_errors(s, t, 0, {.3, .24}, {0, 0})["facing_panel_m"]
          .get<double>(),
      .02);
}
const cb::Panel front =
    cb::panel_poses(cb::Vec::Zero(), cb::Mat::Identity())[0];
double shot(double right = 0, double up = 0) {
  return cb::off_face({3, right, up}, {-1, 0, 0}, front);
}
TEST(ShotFace, Center) { EXPECT_DOUBLE_EQ(shot(), 0); }
TEST(ShotFace, WidthNotCircle) {
  EXPECT_DOUBLE_EQ(shot(.069), 0);
  EXPECT_NEAR(shot(.073), .073 - cb::kPanelWidth / 2, 1e-12);
}
TEST(ShotFace, CantHeight) {
  double top = cb::kPanelHeight / 2 * std::cos(15 * cb::kPi / 180);
  EXPECT_DOUBLE_EQ(shot(0, top - .001), 0);
  EXPECT_DOUBLE_EQ(shot(0, -(top - .001)), 0);
  EXPECT_GT(shot(0, .062), 0);
}
TEST(ShotFace, BackAndBehind) {
  EXPECT_EQ(cb::off_face({3, 0, 0}, {1, 0, 0}, front), INFINITY);
  EXPECT_EQ(cb::off_face({-3, 0, 0}, {1, 0, 0}, front), INFINITY);
}
namespace {
const std::filesystem::path sim_dir =
    std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
std::filesystem::path reference() {
  return sim_dir.parent_path() / "thornbots_pkg/urdf/sentry.urdf.xacro";
}
struct Joint {
  std::array<double, 3> xyz{}, rpy{};
  std::optional<std::array<double, 3>> axis;
  std::string parent, child;
};
std::array<double, 3> triple(const char *s) {
  std::array<double, 3> out{};
  if (s) {
    std::istringstream in(s);
    for (auto &v : out)
      in >> v;
  }
  return out;
}
std::string defaults(const tinyxml2::XMLDocument &doc, const char *s) {
  std::string out = s ? s : "0 0 0";
  for (auto *arg = doc.RootElement()->FirstChildElement("xacro:arg"); arg;
       arg = arg->NextSiblingElement("xacro:arg")) {
    const auto token = "$(arg " + std::string(arg->Attribute("name")) + ")";
    if (auto pos = out.find(token); pos != std::string::npos)
      out.replace(pos, token.size(), arg->Attribute("default"));
  }
  return out;
}
std::map<std::string, Joint> joints(const std::filesystem::path &file) {
  tinyxml2::XMLDocument doc;
  if (doc.LoadFile(file.c_str()) != tinyxml2::XML_SUCCESS)
    throw std::runtime_error("cannot load " + file.string());
  std::map<std::string, Joint> out;
  for (auto *j = doc.RootElement()->FirstChildElement("joint"); j;
       j = j->NextSiblingElement("joint")) {
    Joint r;
    if (auto *o = j->FirstChildElement("origin")) {
      r.xyz = triple(defaults(doc, o->Attribute("xyz")).c_str());
      r.rpy = triple(defaults(doc, o->Attribute("rpy")).c_str());
    }
    if (auto *a = j->FirstChildElement("axis"))
      r.axis = triple(a->Attribute("xyz"));
    r.parent = j->FirstChildElement("parent")->Attribute("link");
    r.child = j->FirstChildElement("child")->Attribute("link");
    out[j->Attribute("name")] = r;
  }
  return out;
}
void same(const std::array<double, 3> &a, const std::array<double, 3> &b,
          double tol = 1e-12) {
  for (int i = 0; i < 3; ++i)
    EXPECT_NEAR(a[i], b[i], tol);
}
} // namespace
TEST(UrdfConstants, HeadAimCore) {
  auto j = joints(reference());
  namespace core = sim::cv_head_aim;
  same({core::kHeadlinkOriginX, core::kHeadlinkOriginY, core::kHeadlinkOriginZ},
       j.at("headlink").xyz);
  same({core::kHeadpitchOriginX, core::kHeadpitchOriginY,
        core::kHeadpitchOriginZ},
       j.at("headpitch").xyz);
  same({core::kMuzzlelinkOriginX, core::kMuzzlelinkOriginY,
        core::kMuzzlelinkOriginZ},
       joints(sim_dir / "urdf/sentry_v2.urdf.xacro").at("muzzlelink").xyz);
  for (const auto &n : {"headlink", "headpitch", "muzzlelink"})
    same(j.at(n).rpy, {0, 0, 0});
}
TEST(UrdfConstants, EmulatorFK) {
  auto j = joints(reference());
  namespace m = sim::cv_model;
  EXPECT_DOUBLE_EQ(m::kFastenedRotation[2], 0);
  EXPECT_DOUBLE_EQ(m::kHeadlinkRotation[2], j.at("headlink").rpy[2]);
  same(m::kHeadlinkTranslation, j.at("headlink").xyz);
  same(m::kHeadlinkAxis, *j.at("headlink").axis);
  EXPECT_DOUBLE_EQ(m::kHeadpitchRotation[2], j.at("headpitch").rpy[2]);
  same(m::kHeadpitchTranslation, j.at("headpitch").xyz);
  same(m::kHeadpitchAxis, *j.at("headpitch").axis);
  same(m::kCameraTranslation, j.at("cameralink").xyz);
  same(j.at("cameralink").rpy, {0, 0, 0});
}
TEST(UrdfConstants, SimModel) {
  auto ref = joints(reference()),
       actual = joints(sim_dir / "urdf/sentry_v2/sentry_v2.urdf");
  same(actual.at("fastened_2").xyz, {0, 0, 0});
  same(actual.at("fastened_2").rpy, {0, 0, 0});
  for (const auto &n : {"headlink", "headpitch", "lidarlink", "cameralink"}) {
    same(ref.at(n).xyz, actual.at(n).xyz);
    same(ref.at(n).rpy, actual.at(n).rpy);
    ASSERT_EQ(ref.at(n).axis.has_value(), actual.at(n).axis.has_value());
    if (ref.at(n).axis)
      same(*ref.at(n).axis, *actual.at(n).axis);
  }
}
// TODO: thornbots_pkg's URDF still puts the muzzle on the pitch axis.
TEST(UrdfConstants, MuzzleMatchesTheFirmwareBore) {
  std::ifstream in(sim_dir.parent_path() /
                   "firmware/MCBV3/MCB-project/src/subsystems/jetson/Ballistics.hpp");
  if (!in) GTEST_SKIP() << "no firmware checkout";
  const std::string source((std::istreambuf_iterator<char>(in)), {});
  std::smatch m;
  ASSERT_TRUE(std::regex_search(source, m, std::regex("bore_forward = ([0-9.]+)f")));
  EXPECT_NEAR(sim::cv_head_aim::kMuzzlelinkOriginX, std::stod(m[1]), 1e-3);
}
TEST(UrdfConstants, YawCounterclockwise) {
  auto j = joints(reference());
  same(*j.at("headlink").axis, {0, 0, 1});
  same(*j.at("chassis_yaw").axis, {0, 0, 1});
}
TEST(UrdfConstants, HeadingFixedRoot) {
  auto j = joints(reference());
  EXPECT_EQ(j.at("chassis_yaw").parent, "root");
  EXPECT_EQ(j.at("headlink").parent, "root");
  same(j.at("chassis_yaw").xyz, {0, 0, 0});
  same(j.at("chassis_yaw").rpy, {0, 0, 0});
  same(*j.at("chassis_yaw").axis, *j.at("headlink").axis);
  for (int k = 0; k < 4; ++k)
    EXPECT_EQ(j.at("armor_" + std::to_string(k) + "link").parent, "body");
}
// TODO: thornbots_pkg's URDF still has the panels 8.6 deg off and 103.9 mm apart in height.
TEST(UrdfConstants, ArmorFacesTheDiagonals) {
  auto j = joints(sim_dir / "urdf/sentry_v2/sentry_v2.urdf");
  for (int k = 0; k < 4; ++k) {
    const auto &armor = j.at("armor_" + std::to_string(k) + "link");
    const double expected = (k < 2 ? 2 * k + 1 : 2 * k - 7) * cb::kPi / 4;
    EXPECT_NEAR(armor.rpy[2], expected, 1e-8) << k;
    EXPECT_NEAR(std::atan2(armor.xyz[1], armor.xyz[0]), expected, 1e-8) << k;
  }
}
std::map<std::string, std::array<double, 3>> armor_sizes() {
  tinyxml2::XMLDocument doc;
  doc.LoadFile((sim_dir / "urdf/sentry_v2/sentry_v2.urdf").c_str());
  std::map<std::string, std::array<double, 3>> out;
  for (auto *l = doc.RootElement()->FirstChildElement("link"); l;
       l = l->NextSiblingElement("link")) {
    std::string n = l->Attribute("name");
    if (n.rfind("armor_", 0) == 0)
      out[n] = triple(l->FirstChildElement("visual")
                          ->FirstChildElement("geometry")
                          ->FirstChildElement("box")
                          ->Attribute("size"));
  }
  return out;
}
TEST(UrdfConstants, ArmorRules) {
  constexpr double kAcceptedCadArmorSpreadM = 0.0951;
  auto j = joints(sim_dir / "urdf/sentry_v2/sentry_v2.urdf");
  auto sizes = armor_sizes();
  std::vector<double> edges;
  for (int k = 0; k < 4; ++k) {
    auto n = "armor_" + std::to_string(k) + "link";
    EXPECT_NEAR(-j.at(n).rpy[1], 15 * cb::kPi / 180, .5 * cb::kPi / 180);
    edges.push_back(j.at(n).xyz[2] -
                    sizes.at(j.at(n).child)[2] / 2 * std::cos(j.at(n).rpy[1]));
  }
  EXPECT_LE(*std::max_element(edges.begin(), edges.end()) -
                *std::min_element(edges.begin(), edges.end()),
            kAcceptedCadArmorSpreadM);
  EXPECT_GT(*std::min_element(edges.begin(), edges.end()), 0.0);
  EXPECT_LE(*std::max_element(edges.begin(), edges.end()), .400);
}
TEST(UrdfConstants, BenchPanels) {
  auto j = joints(sim_dir / "urdf/sentry_v2/sentry_v2.urdf");
  auto sizes = armor_sizes();
  std::array<double, 2> radius{};
  for (int k = 0; k < 4; ++k) {
    auto &v = j.at("armor_" + std::to_string(k) + "link").xyz;
    radius[k % 2] += std::hypot(v[0], v[1]) / 2;
  }
  for (double v : {cb::kPanelRadiusX, sim::cv_model::kPanelRadiusX})
    EXPECT_NEAR(v, radius[0], .001);
  for (double v : {cb::kPanelRadiusY, sim::cv_model::kPanelRadiusY})
    EXPECT_NEAR(v, radius[1], .001);
  for (double v : {cb::kPanelWidth, sim::cv_model::kPanelWidth})
    EXPECT_NEAR(v, sizes.begin()->second[1], .001);
  for (double v : {cb::kPanelHeight, sim::cv_model::kPanelHeight})
    EXPECT_NEAR(v, sizes.begin()->second[2], .001);
  EXPECT_NEAR(cb::kStagger,
              j.at("armor_0link").xyz[2] - j.at("armor_1link").xyz[2], .001);
  std::ifstream in(sim_dir / "src/bench_world.cpp");
  std::string cpp((std::istreambuf_iterator<char>(in)), {});
  auto value = [&](const std::string &pattern) {
    std::smatch m;
    if (!std::regex_search(cpp, m, std::regex(pattern)))
      throw std::runtime_error("bench_world no longer matches " + pattern);
    return std::stod(m[1]);
  };
  EXPECT_NEAR(value("kPanelWidth = ([0-9.]+)"), sizes.begin()->second[1], .001);
  EXPECT_NEAR(value("kPanelHeight = ([0-9.]+)"), sizes.begin()->second[2],
              .001);
  EXPECT_NEAR(value("\"panel_radius_x\", ([0-9.]+)"), radius[0], .001);
  EXPECT_NEAR(value("\"panel_radius_y\", ([0-9.]+)"), radius[1], .001);
}

TEST(CvBenchCells, SpinDependsOnlyOnTheSpeedInTheName) {
  const auto saved = cb::options;
  std::map<std::string, double> full;
  for (const auto &c : cb::cells(true)) full[c.name] = c.spin;
  EXPECT_NEAR(full.at("flat-speed1-lateral-shooter0"), 1.857, .001);
  EXPECT_DOUBLE_EQ(full.at("flat-speed4-lateral-shooter0"), 1);
  for (const auto &speeds : std::vector<std::vector<double>>{{.5, 1}, {2}, {4}, {4, 1}}) {
    cb::options.speeds = speeds;
    for (bool estimation : {true, false})
      for (const auto &c : cb::cells(estimation))
        if (c.speed > 0) EXPECT_DOUBLE_EQ(c.spin, full.at(c.name)) << c.name;
  }
  cb::options = saved;
}

using CellInputs = std::tuple<std::string, double, double, double, double, double>;
CellInputs inputs(const cb::Cell &c) {
  return {c.layout, c.speed, c.yaw, c.spin, c.stagger, c.start_s};
}
std::map<std::string, CellInputs> by_name(const std::vector<cb::Cell> &cells) {
  std::map<std::string, CellInputs> out;
  for (const auto &c : cells)
    EXPECT_TRUE(out.emplace(c.name, inputs(c)).second) << "duplicate cell " << c.name;
  return out;
}
struct OptionsGuard {
  cb::Options saved = cb::options;
  ~OptionsGuard() { cb::options = saved; }
};

TEST(CvBenchCells, DefaultSweepIsUnchanged) {
  OptionsGuard guard;
  const double s1 = 2 - .5 / 3.5, s2 = 2 - 1.5 / 3.5;
  for (bool estimation : {true, false}) {
    std::vector<std::pair<std::string, CellInputs>> want;
    for (const std::string layout : {"flat", "staggered"}) {
      const double st = layout == "flat" ? 0 : -.095;
      auto add = [&](const std::string &label, double speed, double yaw, double spin,
                     double start = 0) {
        want.push_back({layout + "-" + label + "-lateral-shooter0",
                        {layout, speed, yaw, spin, st, start}});
      };
      add("stationary", 0, 0, 0, estimation && layout == "staggered" ? -2.4 : 0);
      if (estimation) add("stationary45", 0, 45, 0);
      add("speed0.5", .5, 0, 2);
      add("speed1", 1, 0, s1);
      add("speed2", 2, 0, s2);
      add("speed4", 4, 0, 1);
    }
    const auto got = cb::cells(estimation);
    ASSERT_EQ(got.size(), want.size()) << estimation;
    for (size_t i = 0; i < got.size(); ++i) {
      EXPECT_EQ(got[i].name, want[i].first);
      EXPECT_EQ(inputs(got[i]), want[i].second) << got[i].name;
    }
  }
}

TEST(CvBenchCells, FiltersOnlySelect) {
  OptionsGuard guard;
  const std::vector<double> standard = cb::options.speeds;
  struct Filter {
    std::vector<double> speeds;
    std::string layout = "both", k;
    bool skip_stationary = false, only_stationary = false;
  };
  std::vector<Filter> filters;
  for (unsigned mask = 1; mask < 1u << standard.size(); ++mask) {
    Filter f;
    for (size_t i = 0; i < standard.size(); ++i)
      if (mask & 1u << i) f.speeds.push_back(standard[i]);
    filters.push_back(f);
    std::reverse(f.speeds.begin(), f.speeds.end());
    filters.push_back(f);
  }
  for (const std::string layout : {"flat", "staggered"}) {
    filters.push_back({standard, layout});
    filters.push_back({{4}, layout});
    filters.push_back({{.5}, layout});
  }
  filters.push_back({standard, "both", "", true});
  filters.push_back({standard, "both", "", false, true});
  filters.push_back({{4}, "both", "", true});
  filters.push_back({{1}, "staggered", "", false, true});
  for (const std::string k : {"flat", "staggered", "speed4", "speed0.5", "speed1",
                              "stationary", "stationary45", "-lateral-", "nothing"})
    filters.push_back({standard, "both", k});
  for (bool estimation : {true, false}) {
    cb::options = guard.saved;
    const auto full_cells = cb::cells(estimation);
    const auto full = by_name(full_cells);
    std::vector<Filter> all = filters;
    for (const auto &c : full_cells) {
      all.push_back({standard, "both", c.name});
      all.push_back({c.speed > 0 ? std::vector<double>{c.speed} : standard, c.layout, c.name});
    }
    for (const auto &f : all) {
      cb::options = guard.saved;
      cb::options.speeds = f.speeds;
      cb::options.layout = f.layout;
      cb::options.filter = f.k;
      cb::options.skip_stationary = f.skip_stationary;
      cb::options.only_stationary = f.only_stationary;
      std::string label = "speeds";
      for (double s : f.speeds) label += " " + cb::number(s);
      label += " layout " + f.layout + " -k '" + f.k + "' skip " +
               std::to_string(f.skip_stationary) + " only " + std::to_string(f.only_stationary) +
               " estimation " + std::to_string(estimation);
      std::map<std::string, CellInputs> want;
      for (const auto &c : full_cells) {
        const bool picked =
            (f.layout == "both" || f.layout == c.layout) &&
            (c.speed == 0 ? !f.skip_stationary
                          : !f.only_stationary &&
                                std::find(f.speeds.begin(), f.speeds.end(), c.speed) !=
                                    f.speeds.end()) &&
            c.name.find(f.k) != std::string::npos;
        if (picked) want.emplace(c.name, inputs(c));
      }
      EXPECT_EQ(by_name(cb::cells(estimation)), want) << label;
    }
  }
}

TEST(CvBenchCells, OffSweepSpeedsHaveTheDocumentedSpin) {
  OptionsGuard guard;
  const std::map<double, double> spin{{.25, 2}, {.5, 2}, {3, 2 - 2.5 / 3.5}, {4, 1}, {6, 1}};
  std::map<std::string, CellInputs> together;
  cb::options.speeds = {.5, 1, .25, 2, 3, 4, 6};
  for (bool estimation : {true, false})
    for (const auto &[name, in] : by_name(cb::cells(estimation))) together.emplace(name, in);
  for (const auto &[speed, hz] : spin) {
    cb::options.speeds = {speed};
    for (bool estimation : {true, false})
      for (const auto &c : cb::cells(estimation)) {
        if (c.speed == 0) continue;
        EXPECT_EQ(c.spin, hz) << c.name;
        EXPECT_EQ(inputs(c), together.at(c.name)) << c.name;
      }
  }
}

TEST(CvBenchCells, ShotOverridesKeepTheirMeaningUnderFilters) {
  OptionsGuard guard;
  cb::options.shot_spin = .5;
  cb::options.shot_yaw = 30;
  const auto full = by_name(cb::cells(false));
  for (const auto &[name, in] : full) EXPECT_EQ(std::get<3>(in), .5) << name;
  for (double s : guard.saved.speeds) {
    cb::options.speeds = {s};
    for (const auto &[name, in] : by_name(cb::cells(false))) EXPECT_EQ(in, full.at(name)) << name;
  }
}

TEST(CvBenchCells, TurnedTargetsAreExtraAndLimited) {
  OptionsGuard guard;
  const auto standard = by_name(cb::cells(true));
  cb::options.stationary_yaws = {10, 20, 30};
  std::map<std::string, CellInputs> turned;
  for (const auto &c : cb::cells(true)) {
    if (standard.count(c.name)) continue;
    turned.emplace(c.name, inputs(c));
    EXPECT_EQ(cb::LIMITS.count(c.name), 1u) << c.name;
  }
  std::map<std::string, CellInputs> want;
  for (const std::string layout : {"flat", "staggered"})
    for (const int yaw : {10, 20, 30})
      want.emplace(layout + "-stationary" + std::to_string(yaw) + "-lateral-shooter0",
                   CellInputs{layout, 0, yaw, 0, layout == "flat" ? 0 : -.095, 0});
  EXPECT_EQ(turned, want);
  want.insert(standard.begin(), standard.end());
  EXPECT_EQ(by_name(cb::cells(true)), want);
  EXPECT_EQ(cb::cells(false).size(), 10u);
  for (const auto &bad : std::vector<std::vector<double>>{{0}, {45}, {10, 10}, {10.0000001}}) {
    cb::options.stationary_yaws = bad;
    EXPECT_THROW(cb::cells(true), std::runtime_error);
  }
}

TEST(CvBenchCells, NoiseCellsAreExtraStillAnd2MsCellsWithTheirOwnNoise) {
  OptionsGuard guard;
  cb::options.normal_px = 1.5;
  const auto standard = by_name(cb::cells(true));
  for (const auto &c : cb::cells(true)) EXPECT_EQ(c.px, 1.5) << c.name;
  cb::options.noise_px = {2, 3};
  std::map<std::string, double> noisy;
  for (const auto &c : cb::cells(true))
    if (!standard.count(c.name)) {
      noisy.emplace(c.name, c.px);
      const std::string base = c.name.substr(0, c.name.rfind("-px"));
      ASSERT_EQ(standard.count(base), 1u) << c.name;
      EXPECT_EQ(inputs(c), standard.at(base)) << c.name;
    }
  std::map<std::string, double> want;
  for (const std::string layout : {"flat", "staggered"})
    for (const int px : {2, 3})
      for (const std::string speed : {"stationary", "speed2"})
        want.emplace(layout + "-" + speed + "-lateral-shooter0-px" + std::to_string(px), px);
  EXPECT_EQ(noisy, want);
  EXPECT_EQ(cb::cells(false).size(), 10u);
  cb::options.speeds = {1};
  cb::options.skip_stationary = true;
  EXPECT_EQ(cb::cells(true).size(), 2u);
  cb::options = guard.saved;
  cb::options.noise_px = {2};
  for (auto change : std::vector<std::function<void()>>{
           [] { cb::options.measured_normals = false; }, [] { cb::options.path = "radial"; },
           [] { cb::options.blackout = true; }, [] { cb::options.latency = .03; },
           [] { cb::options.chassis = 9; }}) {
    change();
    for (const auto &c : cb::cells(true))
      EXPECT_EQ(c.name.find("-px"), std::string::npos) << c.name;
    cb::options = guard.saved;
    cb::options.noise_px = {2};
  }
  cb::options.noise_px = {0};
  EXPECT_THROW(cb::cells(true), std::runtime_error);
}

TEST(CvBenchCells, CellsWithoutNormalsAreNamedApart) {
  OptionsGuard guard;
  cb::options.stationary_yaws = {10, 20, 30};
  const auto with = cb::cells(true);
  const auto shots = by_name(cb::cells(false));
  cb::options.measured_normals = false;
  const auto without = cb::cells(true);
  ASSERT_EQ(without.size(), with.size());
  for (size_t i = 0; i < with.size(); ++i) {
    EXPECT_EQ(without[i].name, with[i].name + "-nonormals");
    EXPECT_EQ(without[i].noise_key, with[i].name);
    EXPECT_EQ(inputs(without[i]), inputs(with[i])) << with[i].name;
  }
  EXPECT_EQ(by_name(cb::cells(false)), shots);
}

TEST(CvBenchCells, TurnedYawLimitsFailATrackerThatIgnoresNormals) {
  int checked = 0;
  for (const auto &[cell, limits] : cb::LIMITS) {
    if (!std::regex_search(cell, std::regex("stationary(20|30)-")) ||
        cell.find("shooter1") != std::string::npos ||
        cell.find("-nonormals") != std::string::npos)
      continue;
    ++checked;
    // A -nonormals limit is twice its worst run.
    const double worst_without =
        cb::LIMITS.at(cell + "-nonormals").at("yaw_rad") / 2.0;
    EXPECT_LT(limits.at("yaw_rad"), worst_without) << cell;
  }
  EXPECT_EQ(checked, 24);
}

TEST(CvBenchCells, NoiseCellsAt2PxAreLimitedAndAt3PxOnlyReported) {
  for (const std::string layout : {"flat", "staggered"})
    for (const std::string speed : {"stationary", "speed2"})
      for (const std::string shooter : {"0", "1"}) {
        const auto cell = layout + "-" + speed + "-lateral-shooter" + shooter;
        EXPECT_EQ(cb::LIMITS.count(cell + "-px2"), 1u) << cell;
        EXPECT_EQ(cb::LIMITS.count(cell + "-px3"), 0u) << cell;
      }
}

TEST(CvBenchCells, CellsWithAndWithoutNormalsAreLimitedInPairs) {
  int without = 0;
  for (const auto &[cell, limits] : cb::LIMITS) {
    const auto at = cell.find("-nonormals");
    if (at == std::string::npos) {
      if (cell.find("-px") == std::string::npos)
        EXPECT_EQ(cb::LIMITS.count(cell + "-nonormals"), 1u) << cell;
      continue;
    }
    ++without;
    EXPECT_EQ(at + 10, cell.size()) << cell;
    EXPECT_EQ(cb::LIMITS.count(cell.substr(0, at)), 1u) << cell;
  }
  EXPECT_EQ(without, 126);
}

TEST(CvBenchCells, SpeedsThatWouldShareANameAreRejected) {
  OptionsGuard guard;
  cb::options.speeds = {4.0000001};
  EXPECT_THROW(cb::cells(true), std::runtime_error);
  cb::options.speeds = {0.1234567};
  EXPECT_THROW(cb::cells(false), std::runtime_error);
  cb::options.speeds = {1.5, 0.125, 2.75};
  EXPECT_NO_THROW(cb::cells(true));
}

TEST(E2ELifecycle, UsesExitStampAndIncludesTheDisappearanceBoundary) {
  const auto metrics = sim::e2e::lifecycle_metrics({9.9, 12.0, 10.25, 11.99, 12.1}, 10, 12);
  EXPECT_DOUBLE_EQ(metrics.at("time_to_first_shot_s"), .25);
  EXPECT_EQ(metrics.at("shots_fired"), 4);
  EXPECT_EQ(metrics.at("shots_after_disappearance"), 2);
}

TEST(E2ELifecycle, ReportsNoShotAndNoDisappearanceExplicitly) {
  const auto hidden = sim::e2e::lifecycle_metrics({}, 10, 12);
  EXPECT_TRUE(hidden.at("time_to_first_shot_s").is_null());
  EXPECT_EQ(hidden.at("shots_after_disappearance"), 0);
  const auto visible = sim::e2e::lifecycle_metrics({10.5}, 10, std::nullopt);
  EXPECT_TRUE(visible.at("shots_after_disappearance").is_null());
  EXPECT_TRUE(visible.at("target_disappears_s").is_null());
}

TEST(E2ELifecycle, FiringMustStopSoonAfterTheTargetDisappears) {
  const auto failure = [](const std::vector<double> &shots) {
    return sim::e2e::disappearance_failure(sim::e2e::lifecycle_metrics(shots, 10, 20));
  };
  EXPECT_EQ(failure({11, 19.9}), "");
  EXPECT_EQ(failure({11, 20.52}), "");
  EXPECT_NE(failure({11, 20.52, 20.9}), "");
  EXPECT_NE(failure({11, 25, 29.9}), "");
  EXPECT_NE(failure({}), "");
  EXPECT_NE(failure({20.1}), "");
}

TEST(E2ELocalization, RejectsParkedDriftDespitePerfectShotScores) {
  std::vector<cb::Json> records;
  for (int i = 0; i < 100; ++i)
    records.push_back({{"localization_error_m", .09 + .003 * i}});
  EXPECT_FALSE(sim::e2e::localization_accuracy(records).at("passed").get<bool>());
  for (auto &record : records)
    record["localization_error_m"] = .04;
  EXPECT_TRUE(sim::e2e::localization_accuracy(records).at("passed").get<bool>());
  records.back()["localization_error_m"] = .25;
  EXPECT_FALSE(sim::e2e::localization_accuracy(records).at("passed").get<bool>());
}

TEST(E2ELocalization, MissingOrInvalidTransformsCannotPass) {
  EXPECT_FALSE(sim::e2e::localization_accuracy({}).at("passed").get<bool>());
  std::vector<cb::Json> records(100, {{"localization_error_m", .04}});
  for (int i = 0; i < 6; ++i)
    records[i]["localization_error_m"] = nullptr;
  EXPECT_FALSE(sim::e2e::localization_accuracy(records).at("passed").get<bool>());
  records[5]["localization_error_m"] = .04;
  EXPECT_TRUE(sim::e2e::localization_accuracy(records).at("passed").get<bool>());
  records[5]["localization_error_m"] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sim::e2e::localization_accuracy(records).at("passed").get<bool>());
}

TEST(E2EClock, SlowClockCompletesWindow) {
  double sim = 1, wall = 0;
  sim::e2e::score_window(
      10, [&]() { return sim; }, [&]() { return wall; },
      [&]() {
        wall += .1;
        sim += .03;
      });
  EXPECT_GE(sim, 11);
  EXPECT_GT(wall, 30);
}
TEST(E2EClock, StoppedClockFailsPromptly) {
  double clock = 1, wall = 0;
  EXPECT_THROW(sim::e2e::score_window(
                   10, [&]() { return clock; }, [&]() { return wall; },
                   [&]() { wall += .1; }),
               std::runtime_error);
  EXPECT_GT(wall, 5);
  EXPECT_LT(wall, 5.2);
}
TEST(E2EClock, SlowProgressHasNoTotalWallBudget) {
  double sim = 0, wall = 0;
  sim::e2e::score_window(3, [&] { return sim; }, [&] { return wall; },
    [&] { wall += .1; sim += .002; });
  EXPECT_GT(wall, 120);
  EXPECT_THROW(sim::e2e::score_window(3, [&] { return sim; }, [&] { return wall; },
    [&] { wall += .1; }), std::runtime_error);
}
TEST(E2EClock, BackwardsClockFails) {
  double clock = 1, wall = 0;
  EXPECT_THROW(sim::e2e::score_window(
                   10, [&]() { return clock; }, [&]() { return wall; },
                   [&]() {
                     wall += .1;
                     clock -= .1;
                   }),
               std::runtime_error);
}
namespace {
cb::Json scored_shot(double tracker_m, double gimbal_yaw_deg) {
  return {{"miss_breakdown", {{"tracker", {tracker_m, .0, .3}}}},
          {"gimbal_yaw_error_deg", gimbal_yaw_deg}, {"gimbal_pitch_error_deg", .1}};
}
const std::vector<cb::Json> kBadHead{{{"segment", "s"}, {"head_tf_error_deg", 5.}}};
}  // namespace
TEST(E2EDiagnostics, MapErrorNeverDiagnosed) {
  EXPECT_TRUE(sim::e2e::diagnosis(
                  {{{"segment", "s"}, {"localization_error_m", 2.}}}, "s", {scored_shot(.01, .2)})
                  .is_null());
}
TEST(E2EDiagnostics, TrackerThenStampsThenGimbal) {
  const auto blamed = [](const auto &route, const cb::Json &record) {
    return sim::e2e::diagnosis(route, "s", {record}).template get<std::string>();
  };
  EXPECT_EQ(blamed(kBadHead, scored_shot(.5, 5)).find("target_tracker"), 0U);
  EXPECT_EQ(blamed(kBadHead, scored_shot(.01, 5)).find("pose/TF"), 0U);
  EXPECT_EQ(blamed(std::vector<cb::Json>{}, scored_shot(.01, 5)).find("MCB/gimbal"), 0U);
}
TEST(E2EDiagnostics, NamesTheHopsItCouldNotMeasure) {
  const std::vector<cb::Json> renode{{{"hit", false}, {"miss_breakdown", {{"none", "no target"}}}}};
  EXPECT_TRUE(sim::e2e::diagnosis({}, "s", renode).is_null());
  EXPECT_EQ(sim::e2e::unmeasured_hops({}, "s", renode),
            (cb::Json{"tracker", "head TF", "gimbal"}));
  EXPECT_EQ(sim::e2e::unmeasured_hops(kBadHead, "s", {scored_shot(.01, .2)}), cb::Json::array());
}
