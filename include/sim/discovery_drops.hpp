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

#ifndef SIM__DISCOVERY_DROPS_HPP_
#define SIM__DISCOVERY_DROPS_HPP_

#include <cstdint>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace sim
{
class DiscoveryDrops
{
public:
  explicit DiscoveryDrops(size_t domain, std::string table = "/proc/net/udp")
  : first_port_(7400 + 250 * domain), table_(std::move(table)) {}

  // Throws if the table can't be read: that isn't "no drops".
  uint64_t poll()
  {
    std::ifstream file(table_);
    std::string line;
    if (!std::getline(file, line)) {
      throw std::runtime_error("cannot read discovery packet drops from " + table_);
    }
    uint64_t fresh = 0;
    std::map<std::string, uint64_t> now;
    while (std::getline(file, line)) {
      std::istringstream words(line);
      std::vector<std::string> w;
      for (std::string word; words >> word; ) {w.push_back(word);}
      const auto colon = w.size() > 9 ? w[1].find(':') : std::string::npos;
      if (colon == std::string::npos) {continue;}
      const auto port = std::stoul(w[1].substr(colon + 1), nullptr, 16);
      // RTPS ports: even offsets carry discovery, odd ones user data.
      if (port < first_port_ || port >= first_port_ + 250 || (port - first_port_) % 2) {continue;}
      const uint64_t drops = std::stoull(w.back());
      const auto & inode = w[9];
      const auto last = seen_.find(inode);
      const uint64_t before = last == seen_.end() ? 0 : last->second;
      if (drops > before) {fresh += drops - before;}
      now[inode] = drops;
    }
    seen_ = std::move(now);
    return fresh;
  }

private:
  size_t first_port_;
  std::string table_;
  std::map<std::string, uint64_t> seen_;
};
}

#endif
