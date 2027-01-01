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

#include "sim/pose_history.hpp"

#include <algorithm>

namespace sim::e2e {
namespace {
Matrix gz_iso(const gz::msgs::Pose &p) {
  return combat::pose_matrix(
      {p.position().x(), p.position().y(), p.position().z()},
      Eigen::Quaterniond(p.orientation().w(), p.orientation().x(),
                         p.orientation().y(), p.orientation().z()));
}

Matrix interpolate(const Matrix &x, const Matrix &y, double f) {
  Matrix out = Matrix::Identity();
  out.block<3, 1>(0, 3) =
      (1 - f) * x.block<3, 1>(0, 3) + f * y.block<3, 1>(0, 3);
  out.block<3, 3>(0, 0) = Eigen::Quaterniond(x.block<3, 3>(0, 0))
                              .slerp(f, Eigen::Quaterniond(y.block<3, 3>(0, 0)))
                              .toRotationMatrix();
  return out;
}
}

void PoseHistory::add(const std::string &name, const gz::msgs::Pose_V &msg) {
  const gz::msgs::Pose *model = nullptr, *root = nullptr, *head = nullptr;
  for (const auto &p : msg.pose()) {
    if (p.name() == name)
      model = &p;
    else if (p.name() == name + "::root")
      root = &p;
    else if (p.name() == name + "::head_pitch")
      head = &p;
  }
  if (!model || !root)
    return;
  const double t = model->header().stamp().sec() +
                   model->header().stamp().nsec() * 1e-9;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!history_.empty() && t <= history_.back().first)
    return;
  const Matrix m = gz_iso(*model);
  history_.push_back(
      {t, {m * gz_iso(*root),
           head ? std::optional<Matrix>(m * gz_iso(*head)) : std::nullopt}});
  while (history_.front().first < t - 3)
    history_.pop_front();
}

std::optional<double> PoseHistory::newest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return history_.empty() ? std::nullopt
                          : std::optional<double>(history_.back().first);
}

std::optional<Pose> PoseHistory::at(double t) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (history_.empty() || t < history_.front().first ||
      t > history_.back().first)
    return {};
  const auto i =
      std::lower_bound(history_.begin(), history_.end(), t,
                       [](const auto &a, double b) { return a.first < b; });
  if (i == history_.begin() || i->first == t)
    return i->second;
  const auto &a = *(i - 1), &b = *i;
  const double f = (t - a.first) / (b.first - a.first);
  Pose out{interpolate(a.second.root, b.second.root, f), std::nullopt};
  if (a.second.head && b.second.head)
    out.head = interpolate(*a.second.head, *b.second.head, f);
  return out;
}
}
