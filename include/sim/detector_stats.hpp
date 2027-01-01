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

#ifndef SIM__DETECTOR_STATS_HPP_
#define SIM__DETECTOR_STATS_HPP_

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

namespace sim
{

// A detector's measured scores, in the JSON that model-training's `score_v6.py set --json` writes.
struct DetectorStats
{
  struct Band
  {
    double from_m, to_m, recall, class_accuracy;
  };
  std::vector<Band> bands;  // by range; empty: the overall scores everywhere
  double recall = 1.0, class_accuracy = 1.0;
  double false_per_frame = 0.0;
  // Corner error length, px of the robot's 960x540 stream: P(error > e) = exp(-(e / scale)^shape).
  double corner_scale_px = 0.0, corner_shape = 2.0;
};

struct DetectorDraw
{
  bool found = true;
  int class_id = 0;
  std::array<Eigen::Vector2d, 4> corner_px;  // x right, y down; TL, TR, BR, BL

  // Bearing error of the panel's centre, rad: the mean of its corners'.
  Eigen::Vector2d centre_rad() const;
};

struct FalseDetection
{
  double u, v;  // 0 to 1 across and down the image
  double range_m;
  int class_id;
};

inline const double kDetectorFocalPx = 480.0 / std::tan(1.204277 / 2.0);  // 960x540 colour stream
constexpr int kDetectorClasses = 8;  // 0-3 blue, 4-7 red
constexpr double kFalseNearM = 1.0, kFalseFarM = 8.0;

inline Eigen::Vector2d DetectorDraw::centre_rad() const
{
  return (corner_px[0] + corner_px[1] + corner_px[2] + corner_px[3]) / 4.0 / kDetectorFocalPx;
}

namespace detail
{
inline double share(const nlohmann::json & from, const char * key)
{
  const double value = from.at(key).get<double>();
  if (!(value >= 0.0 && value <= 1.0)) {
    throw std::invalid_argument(std::string("detector stats: ") + key + " must be in [0, 1]");
  }
  return value;
}

// score_v6.py writes one entry per confidence threshold.
inline const nlohmann::json & at_confidence(const nlohmann::json & scores, double confidence)
{
  if (scores.contains("recall")) {return scores;}
  for (const auto & [key, value] : scores.items()) {
    size_t used = 0;
    double at = -1.0;
    try {at = std::stod(key, &used);} catch (const std::exception &) {continue;}
    if (used == key.size() && std::abs(at - confidence) < 1e-6) {return value;}
  }
  throw std::invalid_argument(
          "detector stats: no scores at confidence " + std::to_string(confidence));
}
}  // namespace detail

inline DetectorStats parse_detector_stats(const nlohmann::json & scores, double confidence)
{
  const auto & s = detail::at_confidence(scores, confidence);
  DetectorStats out;
  out.recall = detail::share(s, "recall");
  out.class_accuracy = detail::share(s, "klass");
  const double images = s.at("images").get<double>(), wrong = s.at("false").get<double>();
  if (!(images > 0.0 && wrong >= 0.0)) {
    throw std::invalid_argument("detector stats: images must be > 0 and false >= 0");
  }
  out.false_per_frame = wrong / images;
  for (const auto & band : s.value("by_metres", nlohmann::json::array())) {
    if (band.at("labels").get<double>() <= 0.0) {continue;}  // unmeasured: the overall scores
    const double from = band.at("metres").at(0).get<double>();
    const double to = band.at("metres").at(1).get<double>();
    if (!(from >= 0.0 && to > from)) {
      throw std::invalid_argument("detector stats: bad metres band");
    }
    out.bands.push_back({from, to, detail::share(band, "recall"), detail::share(band, "klass")});
  }
  if (s.contains("corner_px") && !s.at("corner_px").is_null()) {
    const double median = s.at("corner_px").at(0).get<double>();
    const double p90 = s.at("corner_px").at(1).get<double>();
    if (!(median > 0.0 && p90 > median)) {
      throw std::invalid_argument("detector stats: corner_px must be [median, 90%], rising");
    }
    out.corner_shape = std::log(std::log(10.0) / std::log(2.0)) / std::log(p90 / median);
    out.corner_scale_px = median / std::pow(std::log(2.0), 1.0 / out.corner_shape);
  } else if (s.contains("corner_px_mean")) {
    const double mean = s.at("corner_px_mean").get<double>();
    if (!(mean >= 0.0)) {throw std::invalid_argument("detector stats: corner_px_mean < 0");}
    out.corner_scale_px = mean / std::tgamma(1.5);
  }
  return out;
}

// A path, or a name in share/sim/detectors without ".json".
inline DetectorStats load_detector_stats(const std::string & name, double confidence)
{
  const std::filesystem::path path = name.find('/') != std::string::npos ?
    std::filesystem::path(name) :
    std::filesystem::path(ament_index_cpp::get_package_share_directory("sim")) / "detectors" /
    (name + ".json");
  std::ifstream in(path);
  if (!in) {throw std::invalid_argument("detector stats not found: " + path.string());}
  try {
    return parse_detector_stats(nlohmann::json::parse(in), confidence);
  } catch (const std::exception & error) {
    throw std::invalid_argument(path.string() + ": " + error.what());
  }
}

template<typename Rng>
DetectorDraw draw_detection(
  const DetectorStats & stats, double range_m, int class_id, Rng & rng)
{
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  double recall = stats.recall, accuracy = stats.class_accuracy;
  for (const auto & band : stats.bands) {
    if (range_m >= band.from_m && range_m < band.to_m) {
      recall = band.recall;
      accuracy = band.class_accuracy;
    }
  }
  DetectorDraw out;
  out.found = uniform(rng) < recall;
  const bool right = uniform(rng) < accuracy;
  const int other = 1 + static_cast<int>(uniform(rng) * 3.0);
  // A misread keeps the team colour.
  out.class_id = right ? class_id : class_id / 4 * 4 + (class_id % 4 + other) % 4;
  for (auto & corner : out.corner_px) {
    const double length = stats.corner_scale_px *
      std::pow(-std::log(1.0 - uniform(rng)), 1.0 / stats.corner_shape);
    const double angle = 2.0 * M_PI * uniform(rng);
    corner = {length * std::cos(angle), length * std::sin(angle)};
  }
  return out;
}

template<typename Rng>
std::vector<FalseDetection> draw_false_detections(const DetectorStats & stats, Rng & rng)
{
  std::vector<FalseDetection> out;
  if (stats.false_per_frame <= 0.0) {return out;}
  std::poisson_distribution<int> count(stats.false_per_frame);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  for (int n = count(rng); n > 0; --n) {
    FalseDetection f;
    f.u = uniform(rng);
    f.v = uniform(rng);
    f.range_m = kFalseNearM + (kFalseFarM - kFalseNearM) * uniform(rng);
    f.class_id = static_cast<int>(uniform(rng) * kDetectorClasses);
    out.push_back(f);
  }
  return out;
}

// Camera axes: x forward, y left, z up.
inline Eigen::Vector3d shift_bearing(
  const Eigen::Vector3d & point, const Eigen::Vector2d & right_down_rad)
{
  return point + point.x() * Eigen::Vector3d(0.0, -right_down_rad.x(), -right_down_rad.y());
}

inline Eigen::Vector3d false_position(const FalseDetection & f, double hfov, double vfov)
{
  const Eigen::Vector3d ray(
    1.0, (1.0 - 2.0 * f.u) * std::tan(hfov / 2.0), (1.0 - 2.0 * f.v) * std::tan(vfov / 2.0));
  return f.range_m * ray.normalized();
}

// A panel-sized detection square to the camera, for a false detection at `centre`.
template<typename Detection>
void fill_false_detection(
  Detection & d, const Eigen::Vector3d & centre, double width_m, double height_m)
{
  const double w = width_m / 2.0, h = height_m / 2.0;
  const std::array<Eigen::Vector2d, 4> offsets{{{w, h}, {-w, h}, {-w, -h}, {w, -h}}};
  for (size_t i = 0; i < offsets.size(); ++i) {
    d.corners[i].x = static_cast<float>(centre.x());
    d.corners[i].y = static_cast<float>(centre.y() + offsets[i].x());
    d.corners[i].z = static_cast<float>(centre.z() + offsets[i].y());
  }
  d.center.x = static_cast<float>(centre.x());
  d.center.y = static_cast<float>(centre.y());
  d.center.z = static_cast<float>(centre.z());
  d.depth_m = static_cast<float>(centre.x());
}

}  // namespace sim

#endif
