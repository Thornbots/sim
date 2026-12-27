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

#ifndef SIM__MCB_FIRMWARE_HPP_
#define SIM__MCB_FIRMWARE_HPP_
#include <algorithm>
#include <array>
#include <cerrno>
#include <atomic>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

#include "sim/mcb_protocol.hpp"
#include "sim/mcb_motor.hpp"
#include "sim/referee_launcher.hpp"
extern char **environ;
namespace sim::mcb_firmware {
constexpr double kPi = 3.14159265358979323846;
constexpr double kStartYaw = kPi / 2;
[[noreturn]] inline void system_error(const std::string &operation) {
  throw std::runtime_error(operation + ": " + std::strerror(errno));
}

inline void close_fd(int &fd) {
  if (fd >= 0) {
    ::close(fd);
    fd = -1;
  }
}

inline double wrap(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline std::array<double, 2> rotate(double x, double y, double angle) {
  const double c = std::cos(angle), s = std::sin(angle);
  return {c * x - s * y, s * x + c * y};
}

inline void append_u16(std::vector<uint8_t> &bytes, uint16_t value) {
  bytes.push_back(value & 0xff);
  bytes.push_back(value >> 8);
}

inline void append_u32(std::vector<uint8_t> &bytes, uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8) {
    bytes.push_back((value >> shift) & 0xff);
  }
}

inline void append_float(std::vector<uint8_t> &bytes, double value) {
  const float f = static_cast<float>(value);
  uint32_t bits;
  static_assert(sizeof(bits) == sizeof(f));
  std::memcpy(&bits, &f, sizeof(bits));
  append_u32(bytes, bits);
}

inline uint32_t read_u32(const uint8_t *data) {
  return static_cast<uint32_t>(data[0]) | static_cast<uint32_t>(data[1]) << 8 |
         static_cast<uint32_t>(data[2]) << 16 |
         static_cast<uint32_t>(data[3]) << 24;
}

inline float read_float(const uint8_t *data) {
  const uint32_t bits = read_u32(data);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

inline uint16_t referee_u16(int64_t value) {
  if (value < 0 || value > 65535) {
    throw std::out_of_range("referee value outside uint16 range");
  }
  return static_cast<uint16_t>(value);
}

inline uint8_t referee_u8(int64_t value) {
  if (value < 0 || value > 255) {
    throw std::out_of_range("referee value outside uint8 range");
  }
  return static_cast<uint8_t>(value);
}

// Set by the gz system when gz is told to stop; ends blocking firmware waits.
inline std::atomic<bool> &cancelled() {
  static std::atomic<bool> flag{false};
  return flag;
}

struct Referee {
  int64_t game_type = 4, game_stage = 4, stage_time_remaining = 300,
          robot_id = 107;
  int64_t current_hp = 400, max_hp = 400, hurt_armor_id = 0;
  bool restoration_zone = false, exchange_zone = false,
       central_buff_zone = false;
  bool shooter_power = true, chassis_power = true;
  int64_t chassis_power_limit = 80;  // W: ARCC S2 sentry, 3v3; Sentry Tournament is 120
  uint16_t barrel_heat = 0;
  int64_t barrel_cooling = RefereeLauncher::kCoolingPerSecond;
  int64_t barrel_heat_limit = RefereeLauncher::kHeatLimit;

  template <typename Parameter> void apply(const Parameter &p) {
    const auto &n = p.get_name();
    if (n == "game_type") {
      game_type = p.as_int();
    } else if (n == "game_stage") {
      game_stage = p.as_int();
    } else if (n == "stage_time_remaining") {
      stage_time_remaining = p.as_int();
    } else if (n == "robot_id") {
      robot_id = p.as_int();
    } else if (n == "current_hp") {
      current_hp = p.as_int();
    } else if (n == "max_hp") {
      max_hp = p.as_int();
    } else if (n == "hurt_armor_id") {
      hurt_armor_id = p.as_int();
    } else if (n == "restoration_zone") {
      restoration_zone = p.as_bool();
    } else if (n == "exchange_zone") {
      exchange_zone = p.as_bool();
    } else if (n == "central_buff_zone") {
      central_buff_zone = p.as_bool();
    } else if (n == "chassis_power") {
      chassis_power = p.as_bool();
    } else if (n == "chassis_power_limit") {
      chassis_power_limit = p.as_int();
    } else if (n == "shooter_power") {
      shooter_power = p.as_bool();
    }
  }
};

// The largest value referee_frames can encode for an integer referee parameter;
// nullopt for any other name.
inline std::optional<int64_t> referee_max(const std::string &name) {
  if (name == "game_type" || name == "game_stage") return 15;
  if (name == "hurt_armor_id") return 3;
  if (name == "robot_id") return 255;
  if (name == "stage_time_remaining" || name == "current_hp" || name == "max_hp" ||
      name == "chassis_power_limit") {
    return 65535;
  }
  return std::nullopt;
}

// Why a referee parameter cannot go on the wire; empty if it can.
template <typename Parameter> std::string referee_error(const Parameter &p) {
  const auto max = referee_max(p.get_name());
  if (!max || (p.as_int() >= 0 && p.as_int() <= *max)) return "";
  return p.get_name() + " must be 0.." + std::to_string(*max) + ", not " +
         std::to_string(p.as_int());
}

inline std::vector<uint8_t> referee_frames(const Referee &ref) {
  std::vector<uint8_t> result;
  const auto frame = [&result](uint16_t kind,
                               const std::vector<uint8_t> &payload) {
    const auto packet = mcb_protocol::encode_frame(kind, payload);
    result.insert(result.end(), packet.begin(), packet.end());
  };
  if (ref.game_type < 0 || ref.game_type > 15 || ref.game_stage < 0 || ref.game_stage > 15) {
    throw std::out_of_range("referee game type or stage outside 4 bits");
  }
  std::vector<uint8_t> game{static_cast<uint8_t>(ref.game_type | ref.game_stage << 4)};
  append_u16(game, referee_u16(ref.stage_time_remaining));
  game.insert(game.end(), 8, 0);
  frame(0x0001, game);
  frame(0x0206, {static_cast<uint8_t>(ref.hurt_armor_id & 3)});
  std::vector<uint8_t> robot{referee_u8(ref.robot_id), 1};
  for (const auto value : {ref.current_hp, ref.max_hp, ref.barrel_cooling,
                           ref.barrel_heat_limit, ref.chassis_power_limit}) {
    append_u16(robot, referee_u16(value));
  }
  robot.push_back(1 | static_cast<uint8_t>(ref.chassis_power) << 1 |
                  static_cast<uint8_t>(ref.shooter_power) << 2);
  frame(0x0201, robot);
  std::vector<uint8_t> power;
  append_u16(power, 24000);
  append_u16(power, 0);
  append_float(power, 0.0);
  for (const uint16_t value : std::array<uint16_t, 4>{60, ref.barrel_heat, 0, 0}) {
    append_u16(power, value);
  }
  frame(0x0202, power);
  std::vector<uint8_t> zones;
  append_u32(zones, static_cast<uint32_t>(ref.restoration_zone) << 19 |
                        static_cast<uint32_t>(ref.exchange_zone) << 20 |
                        static_cast<uint32_t>(ref.central_buff_zone) << 23);
  frame(0x0209, zones);
  return result;
}

// Writes what a non-blocking PTY will take and returns how many bytes it would
// not. A UART does not stall or reset the MCB when nobody listens, so a full
// PTY loses bytes; it is not an error.
inline size_t write_pty(int fd, const uint8_t *data, size_t size) {
  while (size > 0) {
    const auto sent = ::write(fd, data, size);
    if (sent > 0) {
      data += sent;
      size -= static_cast<size_t>(sent);
    } else if (sent == 0 || errno == EAGAIN || errno == EWOULDBLOCK || errno == EIO) {
      break;
    } else if (errno != EINTR) {
      system_error("write pty");
    }
  }
  return size;
}

class PtyLink {
public:
  explicit PtyLink(const std::string &link) : link_(link) {
    if (openpty(&master_, &slave_, nullptr, nullptr, nullptr) < 0) {
      system_error("openpty");
    }
    try {
      termios settings{};
      if (tcgetattr(slave_, &settings) < 0) {
        system_error("tcgetattr");
      }
      cfmakeraw(&settings);
      if (tcsetattr(slave_, TCSAFLUSH, &settings) < 0) {
        system_error("tcsetattr");
      }
      if (fcntl(master_, F_SETFL, fcntl(master_, F_GETFL) | O_NONBLOCK) < 0 ||
          fcntl(master_, F_SETFD, FD_CLOEXEC) < 0 ||
          fcntl(slave_, F_SETFD, FD_CLOEXEC) < 0) {
        system_error("fcntl pty");
      }
      const char *name = ttyname(slave_);
      if (name == nullptr) {
        system_error("ttyname");
      }
      slave_name_ = name;
      // A link whose pty still exists belongs to a live stack: refuse it. A
      // dangling link, a plain file, or a link to the pty just opened here (a
      // killed owner's pts number, reused) is stale and replaced.
      struct stat info{};
      if (lstat(link_.c_str(), &info) == 0) {
        struct stat target{}, own{};
        if (fstat(slave_, &own) < 0) {
          system_error("fstat pty");
        }
        if (S_ISLNK(info.st_mode) && stat(link_.c_str(), &target) == 0 &&
            target.st_rdev != own.st_rdev) {
          throw std::runtime_error("MCB pty link " + link_ + " is owned by a live stack; "
                                   "set a unique mcb_device_link per stack");
        }
        if (unlink(link_.c_str()) < 0) {
          system_error("unlink pty link");
        }
      }
      if (symlink(slave_name_.c_str(), link_.c_str()) < 0) {
        system_error("symlink pty");
      }
      linked_ = true;
    } catch (...) {
      close_fd(master_);
      close_fd(slave_);
      throw;
    }
  }

  ~PtyLink() {
    // Only remove the link while it still names this pty.
    if (linked_) {
      char target[PATH_MAX];
      const auto length = readlink(link_.c_str(), target, sizeof(target) - 1);
      if (length >= 0 && std::string(target, static_cast<size_t>(length)) == slave_name_) {
        unlink(link_.c_str());
      }
    }
    close_fd(master_);
    close_fd(slave_);
  }

  std::vector<uint8_t> read_data() {
    std::vector<uint8_t> bytes;
    uint8_t buffer[4096];
    while (true) {
      const auto count = ::read(master_, buffer, sizeof(buffer));
      if (count < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EIO) {
          break;
        }
        system_error("read pty");
      }
      if (count == 0) {
        break;
      }
      bytes.insert(bytes.end(), buffer, buffer + count);
    }
    return bytes;
  }
  void write_data(const std::vector<uint8_t> &bytes) {
    dropped_ += write_pty(master_, bytes.data(), bytes.size());
  }
  size_t dropped() const { return dropped_; }
  int master() const { return master_; }
  int slave() const { return slave_; }
  const std::string &link() const { return link_; }
  const std::string &slave_name() const { return slave_name_; }

private:
  int master_ = -1, slave_ = -1;
  size_t dropped_ = 0;
  std::string link_, slave_name_;
  bool linked_ = false;
};

struct GzHardware {
  // Boot-relative pod input stays raw; firmware alone owns navigation corrections.
  bool ready = false, seen_odom = false, seen_joints = false;
  double chassis_yaw = 0.0, chassis_rate = 0.0;
  std::array<double, 2> pos{}, vel{}, yaw_joint{}, pitch_joint{};
  std::optional<std::array<double, 3>> boot;

  double turret_world_yaw() const { return chassis_yaw + yaw_joint[0]; }

  void maybe_boot() {
    if (!boot && seen_odom && seen_joints) {
      boot = std::array<double, 3>{pos[0], pos[1], chassis_yaw};
      ready = true;
    }
  }

  template <typename Odometry> void on_odom(const Odometry &msg) {
    const auto &q = msg.pose.pose.orientation;
    chassis_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    chassis_rate = msg.twist.twist.angular.z;
    pos = {msg.pose.pose.position.x, msg.pose.pose.position.y};
    vel =
        rotate(msg.twist.twist.linear.x, msg.twist.twist.linear.y, chassis_yaw);
    seen_odom = true;
    maybe_boot();
  }

  template <typename JointState> void on_joints(const JointState &msg) {
    for (size_t i = 0; i < msg.name.size(); ++i) {
      if (msg.name[i] == "headlink" || msg.name[i] == "headpitch") {
        auto &joint = msg.name[i] == "headlink" ? yaw_joint : pitch_joint;
        joint = {msg.position.at(i),
                 i < msg.velocity.size() ? msg.velocity[i] : 0.0};
      }
    }
    seen_joints = true;
    maybe_boot();
  }
};

inline uint32_t control_mode(const std::string &drive, bool auto_fire) {
  uint32_t mode;
  if (drive == "stop") mode = 0;
  else if (drive == "simple") mode = 1;
  else if (drive == "auto") mode = 2;
  else if (drive == "external") mode = 3;
  else throw std::invalid_argument("unknown MCB drive mode: " + drive);
  return mode | (auto_fire ? 0 : 4);
}

class Firmware {
public:
  Firmware(int master_fd, const std::string &requested_binary,
           const std::string &drive, bool auto_fire, const std::string &adapter = "") {
    adapter_ = adapter;
    binary_ = requested_binary;
    if (binary_.empty()) {
      const char *override_path = std::getenv("MCB_FIRMWARE_BINARY");
      if (override_path != nullptr && *override_path != '\0') {
        binary_ = override_path;
      } else {
        binary_ = (std::filesystem::path(__FILE__)
                       .parent_path()
                       .parent_path()
                       .parent_path()
                       .parent_path() /
                   (adapter_.empty() ? "firmware/MCBV3/MCB-project/build/sim/scons-release/" :
                                       "firmware/MCBV3/MCB-project/build/hardware/scons-release/") /
                   "MCB-project.elf")
                      .string();
      }
    }
    mode_ = control_mode(drive, auto_fire);
    if (access(binary_.c_str(), adapter_.empty() ? X_OK : R_OK) != 0) {
      throw std::runtime_error(
          "MCB firmware binary not built: " + binary_ +
          (adapter_.empty() ? ". Run src/sim/tools/build_mcb_firmware.sh first, or set " :
                              ". Build scons build robot=sentry profile=release first, or set ") +
          "firmware_binary / MCB_FIRMWARE_BINARY.");
    }
    try {
      spawn(master_fd);
      if (read(4, adapter_.empty() ? 5 : 600) != std::vector<uint8_t>{'M', 'C', 'B', '3'}) {
        throw std::runtime_error(
            "MCB firmware hardware interface version mismatch");
      }
    } catch (...) {
      close();
      throw;
    }
  }

  ~Firmware() { close(); }
  const std::string &binary() const { return binary_; }
  uint32_t time_ms() const { return time_ms_; }
  void set_mode(uint32_t mode) { mode_ = mode; }

  std::array<double, 10> gz_readings(const GzHardware &hw,
                                     const Referee &) const {
    if (!hw.boot) throw std::logic_error("MCB readings require a captured sim spawn");
    const double heading = kStartYaw;
    const double sx = (*hw.boot)[0];
    const double c = std::cos(heading), s = std::sin(heading);
    const double dx = hw.pos[0] - sx, dy = hw.pos[1] - (*hw.boot)[1];
    const double forward = c * dx + s * dy, left = -s * dx + c * dy;
    const double vf = c * hw.vel[0] + s * hw.vel[1],
                 vl = -s * hw.vel[0] + c * hw.vel[1];
    return {-left,
            forward,
            -vl,
            vf,
            hw.turret_world_yaw() - heading,
            hw.chassis_rate + hw.yaw_joint[1],
            hw.yaw_joint[0],
            hw.yaw_joint[1],
            hw.pitch_joint[0],
            hw.pitch_joint[1]};
  }

  struct Output {
    double yaw, pitch, right, forward, spin;
    std::vector<uint32_t> shots;
    mcb_motor::Commands motors{};
  };

  Output step(int64_t cycles, const std::array<double, 10> &readings,
              const Referee &ref,
              const std::vector<uint8_t> &referee_packets = {}) {
    mcb_motor::Plant fixture;
    return step(cycles, readings, ref, fixture.feedback(readings, 0, 0, 0, 0),
                {}, {}, referee_packets);
  }

  Output step(int64_t cycles, const std::array<double, 10> &readings,
              const Referee &ref, const mcb_motor::Feedback &motors,
              const std::array<double, 3> &external = {},
              const std::optional<std::array<double, 6>> &imu = {},
              const std::vector<uint8_t> &referee_packets = {}) {
    if (cycles < 1 || cycles > 100) {
      throw std::invalid_argument(
          "MCB hardware ticks must contain 1..100 cycles");
    }
    const auto packets = referee_packets.empty()
                             ? (time_ms_ == 0 || time_ms_ / 100 != (time_ms_ + cycles) / 100
                                    ? referee_frames(ref)
                                    : std::vector<uint8_t>{})
                             : referee_packets;
    std::vector<uint8_t> input;
    append_u32(input, static_cast<uint32_t>(cycles));
    for (double value : readings) {
      append_float(input, value);
    }
    append_u32(input, static_cast<uint32_t>(packets.size()));
    append_u32(input, mode_);
    for (const auto &motor : motors) input.insert(input.end(), motor.begin(), motor.end());
    for (const double value : external) append_float(input, value);
    const auto sample = imu.value_or(std::array<double, 6>{0, 0, readings[5], 0, 0, 1});
    for (const double value : sample) append_float(input, value);
    input.insert(input.end(), packets.begin(), packets.end());
    size_t offset = 0;
    while (offset < input.size()) {
      // MSG_NOSIGNAL: a firmware that already exited is an error here, not a
      // SIGPIPE that kills the Gazebo server without a word.
      const auto sent = ::send(input_fd_, input.data() + offset,
                               input.size() - offset, MSG_NOSIGNAL);
      if (sent < 0) {
        if (errno == EINTR) {
          continue;
        }
        if (errno == EPIPE || errno == ECONNRESET) {
          throw_exited();
        }
        system_error("write firmware hardware tick");
      }
      offset += static_cast<size_t>(sent);
    }
    const auto output = read(48);
    Output result{
        read_float(output.data()),      read_float(output.data() + 4),
        read_float(output.data() + 8),  read_float(output.data() + 12),
        read_float(output.data() + 16), {}};
    const uint32_t count = read_u32(output.data() + 20);
    time_ms_ = read_u32(output.data() + 24);
    for (size_t i = 0; i < result.motors.size(); ++i) {
      result.motors[i] = static_cast<int16_t>(static_cast<uint16_t>(output[28 + 2 * i]) |
                                             static_cast<uint16_t>(output[29 + 2 * i]) << 8);
    }
    const auto shots = read(static_cast<size_t>(count) * 4);
    for (size_t i = 0; i < count; ++i) {
      result.shots.push_back(read_u32(shots.data() + i * 4));
    }
    return result;
  }

  // The signal that killed the process (0 if none): SIGINT/SIGTERM mean someone is
  // stopping the stack, which kill_launch.sh does to every descendant.
  int exit_signal() const { return exit_signal_; }
  // The process returned 0 on its own: the board adapter does so on SIGINT/SIGTERM.
  bool exited_cleanly() const { return exited_cleanly_; }

private:
  void spawn(int master_fd) {
    int in[2], out[2];
    // A socket, not a pipe, so step() can send with MSG_NOSIGNAL.
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, in) < 0) {
      system_error("socketpair firmware input");
    }
    if (pipe2(out, O_CLOEXEC) < 0) {
      ::close(in[0]);
      ::close(in[1]);
      system_error("pipe firmware output");
    }
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, in[0], STDIN_FILENO);
    posix_spawn_file_actions_adddup2(&actions, out[1], STDOUT_FILENO);
    posix_spawn_file_actions_addclose(&actions, in[0]);
    posix_spawn_file_actions_addclose(&actions, in[1]);
    posix_spawn_file_actions_addclose(&actions, out[0]);
    posix_spawn_file_actions_addclose(&actions, out[1]);
    // dup2 to the same fd clears CLOEXEC in the spawned child's file actions.
    posix_spawn_file_actions_adddup2(&actions, master_fd, master_fd);
    std::vector<std::string> environment;
    for (char **p = environ; *p != nullptr; ++p) {
      if (std::strncmp(*p, "MCB_UART_FD=", 12) != 0 &&
          std::strncmp(*p, "MCB_BOARD_ELF=", 14) != 0) {
        environment.emplace_back(*p);
      }
    }
    environment.push_back("MCB_UART_FD=" + std::to_string(master_fd));
    if (!adapter_.empty()) environment.push_back("MCB_BOARD_ELF=" + binary_);
    std::vector<char *> envp;
    for (auto &entry : environment) {
      envp.push_back(entry.data());
    }
    envp.push_back(nullptr);
    auto executable = adapter_.empty() ? binary_ : adapter_;
    char *argv[] = {executable.data(), nullptr};
    posix_spawnattr_t attributes;
    posix_spawnattr_init(&attributes);
    sigset_t defaults;
    sigemptyset(&defaults);
    sigaddset(&defaults, SIGPIPE);
    posix_spawnattr_setsigdefault(&attributes, &defaults);
    // Parent destruction closes stdin; group SIGINT must not kill a tick mid-read.
    posix_spawnattr_setpgroup(&attributes, 0);
    posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETPGROUP);
    const int error = posix_spawn(&pid_, executable.c_str(), &actions, &attributes,
                                  argv, envp.data());
    posix_spawnattr_destroy(&attributes);
    posix_spawn_file_actions_destroy(&actions);
    ::close(in[0]);
    ::close(out[1]);
    if (error != 0) {
      ::close(in[1]);
      ::close(out[0]);
      pid_ = -1;
      throw std::runtime_error("spawn firmware: " +
                               std::string(std::strerror(error)));
    }
    input_fd_ = in[1];
    output_fd_ = out[0];
  }

  // The process closed its end: reap it, record how it ended and throw. Its
  // descriptors close just before it can be reaped, so allow it a moment.
  [[noreturn]] void throw_exited() {
    std::string code = "None";
    int status = 0;
    for (int i = 0; i < 100; ++i) {
      const auto exited = waitpid(pid_, &status, WNOHANG);
      if (exited == pid_) {
        pid_ = -1;
        if (WIFSIGNALED(status)) exit_signal_ = WTERMSIG(status);
        exited_cleanly_ = WIFEXITED(status) && WEXITSTATUS(status) == 0;
        code = std::to_string(WIFEXITED(status) ? WEXITSTATUS(status)
                                                : -WTERMSIG(status));
        break;
      }
      if (exited < 0 && errno != EINTR) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error("MCB firmware exited (" + code + ")");
  }

  std::vector<uint8_t> read(size_t count, int timeout_seconds = 5) {
    std::vector<uint8_t> data(count);
    size_t offset = 0;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(timeout_seconds);
    while (offset < count) {
      const auto remaining = deadline - std::chrono::steady_clock::now();
      const auto timeout =
          std::chrono::duration_cast<std::chrono::milliseconds>(remaining)
              .count();
      pollfd descriptor{output_fd_, POLLIN, 0};
      if (timeout <= 0) {
        throw std::runtime_error(
            "MCB firmware stopped responding to hardware ticks");
      }
      // Wait in slices so a stop request ends even the 600 s board boot wait.
      const int ready = poll(&descriptor, 1, static_cast<int>(std::min<int64_t>(timeout, 100)));
      if (ready < 0 && errno == EINTR) {
        continue;
      }
      if (ready < 0) {
        system_error("poll firmware");
      }
      if (ready == 0) {
        if (cancelled()) {
          throw std::runtime_error("MCB firmware wait cancelled by a stop request");
        }
        continue;
      }
      const auto received =
          ::read(output_fd_, data.data() + offset, count - offset);
      if (received < 0 && errno == EINTR) {
        continue;
      }
      if (received < 0) {
        system_error("read firmware");
      }
      if (received == 0) {
        throw_exited();
      }
      offset += static_cast<size_t>(received);
    }
    return data;
  }

  void close() {
    close_fd(input_fd_);
    // The board adapter may be inside a Renode advance (~11 s at boot) and never
    // reads the closed stdin; it exits at once on SIGTERM and takes Renode with it.
    if (pid_ > 0 && !adapter_.empty()) kill(pid_, SIGTERM);
    if (pid_ > 0) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      int status = 0;
      bool done = false;
      while (std::chrono::steady_clock::now() < deadline) {
        const auto result = waitpid(pid_, &status, WNOHANG);
        if (result == pid_ || (result < 0 && errno != EINTR)) {
          done = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (!done) {
        kill(pid_, SIGKILL);
        while (waitpid(pid_, &status, 0) < 0 && errno == EINTR) {
        }
      }
      pid_ = -1;
    }
    close_fd(output_fd_);
  }

  std::string binary_, adapter_;
  uint32_t mode_ = 0, time_ms_ = 0;
  pid_t pid_ = -1;
  int exit_signal_ = 0;
  bool exited_cleanly_ = false;
  int input_fd_ = -1, output_fd_ = -1;
};
} // namespace sim::mcb_firmware
#endif // SIM__MCB_FIRMWARE_HPP_
