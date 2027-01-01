// Copyright 2026 Thornbots
// Licensed under the GNU General Public License, version 3 or later.
#ifndef SIM__KEYED_NOISE_HPP_
#define SIM__KEYED_NOISE_HPP_

#include <cstdint>

namespace sim
{

inline uint64_t splitmix64(uint64_t x)
{
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31);
}

inline uint64_t noise_key(uint64_t seed, uint64_t robot, int64_t stamp_ns, uint64_t item = 0)
{
  return splitmix64(
    splitmix64(splitmix64(splitmix64(seed) ^ robot) ^ static_cast<uint64_t>(stamp_ns)) ^ item);
}

}

#endif
