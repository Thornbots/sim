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

#ifndef SIM__PROCESS_HPP_
#define SIM__PROCESS_HPP_
#include <csignal>
#include <functional>
#include <string>
#include <sys/types.h>
#include <vector>
namespace sim {
struct LaunchOptions {
  bool signal_group = false;
  int stop_signal = SIGINT;
  int death_signal = SIGINT;
  bool block_sigint = false;
  // Renode wedges if SIGINTed mid-command, and .NET replaces an ignored SIGINT with its own
  // handler. Only a blocked one stays out; it exits on SIGTERM.
  static LaunchOptions emulator() {
    return {true, SIGTERM, SIGKILL, true};
  }
};
class LaunchTree {
public:
  LaunchTree(std::vector<std::string> command, std::string logfile);
  LaunchTree(std::string name, std::vector<std::string> command,
             std::string logfile, LaunchOptions options = {});
  ~LaunchTree();
  LaunchTree(const LaunchTree &) = delete;
  LaunchTree &operator=(const LaunchTree &) = delete;
  bool alive();
  void stop(double timeout = 15.0,
            const std::function<void()> &progress = {});
  bool clean() const { return clean_; }
  std::string read_log() const;
  std::string log_text() const { return read_log(); }
  pid_t pid() const { return pid_; }

private:
  std::string name_, logfile_;
  pid_t pid_ = -1, group_ = -1;
  LaunchOptions options_;
  bool clean_ = true;
};
void die_with_parent(int signal = SIGINT);
std::string capture(const std::vector<std::string> &command,
                    double timeout = 10.0);
std::string display_error();
bool check_no_orphans(const std::string &label);
}
#endif
