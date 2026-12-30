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
// Packets the kernel dropped, for full receive buffers, on the UDPv4 discovery sockets of one
// ROS domain, whichever process owns them. When a whole stack starts at once these overflow by
// tens of thousands. A publisher that misses a reader's announcement learns of it only when
// Fast DDS repeats it, seconds later, and the reader never gets what was published before.
class DiscoveryDrops
{
public:
  explicit DiscoveryDrops(size_t domain, std::string table = "/proc/net/udp")
  : first_port_(7400 + 250 * domain), table_(std::move(table)) {}

  // New drops since the last call. Throws if the table can't be read: that isn't "no drops".
  uint64_t poll()
  {
    std::ifstream file(table_);
    std::string line;
    if (!std::getline(file, line)) {  // column titles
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
      // RTPS well-known ports: even offsets carry discovery, odd ones user data.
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
}  // namespace sim

#endif  // SIM__DISCOVERY_DROPS_HPP_
