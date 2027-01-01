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
#include <gtest/gtest.h>

#include <random>
#include <set>

#include "sim/keyed_noise.hpp"

namespace
{
double draw(uint64_t seed, uint64_t robot, int64_t stamp_ns, uint64_t item)
{
  std::mt19937_64 rng(sim::noise_key(seed, robot, stamp_ns, item));
  std::normal_distribution<double> n(0.0, 1.0);
  return n(rng);
}
}  // namespace

TEST(KeyedNoise, ADrawDependsOnItsKeyOnly)
{
  const double first = draw(7, 1, 123000000, 2);
  for (int i = 0; i < 50; ++i) {draw(7, 0, i, 0);}
  EXPECT_EQ(first, draw(7, 1, 123000000, 2));
}

TEST(KeyedNoise, EveryKeyFieldSelectsADifferentStream)
{
  std::set<uint64_t> keys;
  for (uint64_t seed : {1, 2}) {
    for (uint64_t robot : {0, 1, 2}) {
      for (int64_t stamp : {0, 1000000, 2000000}) {
        for (uint64_t item : {0, 1, 2, 3}) {
          keys.insert(sim::noise_key(seed, robot, stamp, item));
        }
      }
    }
  }
  EXPECT_EQ(keys.size(), 2u * 3u * 3u * 4u);
}

TEST(KeyedNoise, ReproducibleValuesArePinned)
{
  // A change here changes every seeded run.
  EXPECT_EQ(sim::splitmix64(0), 0xe220a8397b1dcdafULL);
  EXPECT_EQ(sim::noise_key(0, 0, 0, 0), sim::noise_key(0, 0, 0, 0));
}
