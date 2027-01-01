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

#ifndef SIM__SUITE_TIMING_HPP_
#define SIM__SUITE_TIMING_HPP_
#include <functional>
#include <string>
#include <vector>
namespace sim::suite_timing {
void set_sim_clock(std::function<double()> clock);
void reset();
void set_wall_clock_for_testing(std::function<double()> clock);
std::vector<std::string> report();
class Suite {
public:
  explicit Suite(std::string name);
  ~Suite();
  Suite(const Suite &) = delete;
  Suite &operator=(const Suite &) = delete;

private:
  std::string outer_;
};
class Case {
public:
  explicit Case(std::string name);
  ~Case();
  Case(const Case &) = delete;
  Case &operator=(const Case &) = delete;
};
class Phase {
public:
  explicit Phase(std::string name);
  ~Phase();
  Phase(const Phase &) = delete;
  Phase &operator=(const Phase &) = delete;

private:
  std::string name_;
  Phase *outer_;
  double wall_, sim_;
};
}
#endif
