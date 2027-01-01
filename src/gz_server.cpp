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

#include <gz/common/Console.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/config.hh>

#include <csignal>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <string>

#include <pthread.h>

namespace {
int usage() {
  std::cerr << "usage: gz_server WORLD.sdf [-r] [-v LEVEL]\n"
               "  -r: start running (otherwise paused); -v: gz console verbosity 0-4\n";
  return 2;
}
}

int main(int argc, char **argv) {
  // Before any thread exists, so every gz, transport and render thread inherits it.
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);

  std::string world;
  bool run = false;
  int verbosity = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-r") {
      run = true;
    } else if (arg == "-v" && i + 1 < argc) {
      verbosity = std::atoi(argv[++i]);
    } else if (!arg.empty() && arg[0] != '-' && world.empty()) {
      world = arg;
    } else {
      return usage();
    }
  }
  if (world.empty()) return usage();

  gz::common::Console::SetVerbosity(verbosity);
  gz::sim::ServerConfig config;
  gzLogInit(config.LogRecordPath(), "server_console.log");
  gzmsg << "Gazebo Sim Server v" << GZ_SIM_VERSION_FULL << " (sim gz_server)\n";
  if (!config.SetSdfFile(world)) {
    gzerr << "Failed to load world [" << world << "]\n";
    return 1;
  }

  gz::sim::Server server(config);
  if (!server.Run(false, 0, !run)) {
    gzerr << "Server failed to start\n";
    return 1;
  }
  // Poll, so a server that stops itself (/server_control) also exits.
  const timespec poll{0, 100'000'000};
  while (server.Running()) {
    const int signal = sigtimedwait(&stop_signals, nullptr, &poll);
    if (signal == SIGINT || signal == SIGTERM) {
      gzmsg << "gz_server: received signal " << signal << ", stopping\n";
      server.Stop();
      break;
    }
  }
  return 0;
}
