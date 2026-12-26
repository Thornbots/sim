// Copyright 2026 Thornbots. SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>
#include <netinet/in.h>
#include <sys/socket.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "sim/process.hpp"
#include "sim/renode_board.hpp"

namespace {
namespace fs = std::filesystem;
std::string read_file(const fs::path &path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("Cannot read " + path.string());
  return {std::istreambuf_iterator<char>(input), {}};
}
void write_file(const fs::path &path, const std::string &data) {
  std::ofstream output(path);
  output << data;
  if (!output) throw std::runtime_error("Cannot write " + path.string());
}
std::string setting(const char *name, const std::string &fallback = {}) {
  const char *value = std::getenv(name);
  return value && *value ? value : fallback;
}
unsigned available_port() {
  const int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) sim::mcb_firmware::system_error("socket");
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  socklen_t size = sizeof(address);
  const bool ok = bind(fd, reinterpret_cast<sockaddr *>(&address), size) == 0 &&
      getsockname(fd, reinterpret_cast<sockaddr *>(&address), &size) == 0;
  close(fd);
  if (!ok) sim::mcb_firmware::system_error("reserve Renode port");
  return ntohs(address.sin_port);
}
struct Input {
  uint32_t cycles;
  float readings[10];
  uint32_t referee_bytes, mode;
  sim::mcb_motor::Feedback feedback;
  float external[3];
  float imu[6];
};
struct Output {
  float yaw = 0, pitch = 0, right = 0, forward = 0, spin = 0;
  uint32_t shots = 0, time_ms = 0;
  sim::mcb_motor::Commands motors{};
};
static_assert(sizeof(Input) == 168 && sizeof(Output) == 48);
class Emulator {
public:
  explicit Emulator(const std::string &elf) {
    const fs::path root = setting("MCB_RENODE_ROOT", SIM_RENODE_ROOT);
    const fs::path models = setting("MCB_RENODE_MODELS",
        ament_index_cpp::get_package_share_directory("sim") + "/renode");
    char directory[] = "/tmp/mcb-type-c-XXXXXX";
    const char *created = mkdtemp(directory);
    if (!created) sim::mcb_firmware::system_error("mkdtemp");
    directory_ = created;
    auto platform = read_file(root / "platforms/cpus/stm32f4.repl");
    const std::string original = "i2c2: I2C.STM32F1_I2C";
    const auto i2c = platform.find(original);
    if (i2c == std::string::npos) throw std::runtime_error("Unexpected Renode STM32 platform");
    platform.replace(i2c, original.size(), "i2c2: I2C.TypeCI2C");
    for (size_t can = platform.find("CAN.STMCAN"); can != std::string::npos;
         can = platform.find("CAN.STMCAN", can))
      platform.replace(can, std::string("CAN.STMCAN").size(), "CAN.TypeCCan");
    auto devices = read_file(models / "TypeC.repl");
    const auto include = devices.find("using \"");
    devices.erase(include, devices.find('\n', include) - include + 1);
    write_file(directory_ / "board.repl", platform + "\n" + devices);
    sim::capture({"arm-none-eabi-objcopy", "-O", "binary", elf,
                  (directory_ / "flash.bin").string()});
    if (!fs::exists(directory_ / "flash.bin")) throw std::runtime_error("ELF extraction failed");
    const auto port = std::to_string(available_port());
    const auto script = directory_ / "board.resc";
    write_file(script,
        "logLevel 2\ninclude @" + (models / "TypeC.cs").string() +
        "\ninclude @" + (models / "TypeCI2C.cs").string() +
        "\nmach create \"type-c\"\nmachine LoadPlatformDescription @" +
        (directory_ / "board.repl").string() + "\nsysbus LoadSymbolsFrom @" + elf +
        " true\nsysbus LoadBinary @" + (directory_ / "flash.bin").string() +
        " 0x08000000\nemulation CreateCANHub \"bus1\"\n"
        "emulation CreateCANHub \"bus2\"\nconnector Connect sysbus.can1 bus1\n"
        "connector Connect sysbus.motors1 bus1\nconnector Connect sysbus.can2 bus2\n"
        "connector Connect sysbus.motors2 bus2\nsysbus.adc1 FeedSample 3584 6 1000000\n"
        "emulation CreateExternalControlServer \"server\" " + port + "\n");
    process_ = std::make_unique<sim::LaunchTree>("renode",
        std::vector<std::string>{(root / "renode").string(), "--disable-gui", "--plain",
                                  "--port", "-1", script.string()},
        (directory_ / "renode.log").string(), sim::LaunchOptions::emulator());
    // A deadlock guard, not a speed limit: a loaded host starts .NET Renode slowly
    // (10 s timed out a full E2E bring-up in a 4-CPU container).
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
    while (!sim::type_c::listening(std::stoul(port))) {
      if (!process_->alive()) throw std::runtime_error(process_->read_log());
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("Renode control-server startup timeout (120 s)");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    board_ = std::make_unique<sim::type_c::Board>(port);
  }
  sim::type_c::Board &board() { return *board_; }
  const fs::path &directory() const { return directory_; }
private:
  fs::path directory_;
  std::unique_ptr<sim::LaunchTree> process_;
  std::unique_ptr<sim::type_c::Board> board_;
};
}

// Exit at once on SIGINT/SIGTERM. The board's power-on guard is one ~11 s Renode
// call that cannot be interrupted, and gz stops waiting for this process long
// before it ends. Renode has no state to save and dies with its parent (SIGKILL).
extern "C" void on_stop(int) { _exit(0); }

int main() {
  struct sigaction stop{};
  stop.sa_handler = on_stop;
  sigaction(SIGINT, &stop, nullptr);
  sigaction(SIGTERM, &stop, nullptr);
  // LaunchTree diagnostics must not enter the binary hardware pipe.
  std::cout.rdbuf(std::cerr.rdbuf());
  try {
    const auto elf = setting("MCB_BOARD_ELF");
    const auto uart_fd = setting("MCB_UART_FD");
    if (elf.empty() || uart_fd.empty()) throw std::runtime_error("MCB_BOARD_ELF and MCB_UART_FD are required");
    const int uart = std::stoi(uart_fd);
    if (fcntl(uart, F_SETFL, O_NONBLOCK) < 0) sim::mcb_firmware::system_error("UART fcntl");
    // Otherwise it is the relay's socket, which the plugin drains every step.
    const bool pty = isatty(uart) == 1;
    Emulator emulator(elf);
    auto &board = emulator.board();
    // The board deliberately requires an absent remote during its power-on guard.
    const auto boot_start = std::chrono::steady_clock::now();
    board.advance(3500000);
    std::cerr << "Type C power-on guard completed in " <<
        std::chrono::duration<double>(std::chrono::steady_clock::now() - boot_start).count()
        << " wall seconds\n";
    sim::mcb_motor::Plant plant;
    std::array<double, 10> readings{};
    board.sensors(readings);
    board.feedback(plant.feedback(readings, 0, 0, 0, 0));
    sim::mcb_firmware::Referee referee;
    referee.game_stage = 2;
    sim::mcb_protocol::DJISerial parser;
    std::optional<sim::mcb_protocol::Pose> initial;
    // Stationary calibration: inputs are constant, so advance 10 ms at a time.
    for (unsigned step = 0; step < 600 && !initial; ++step) {
      if (step % 10 == 0) board.referee(sim::mcb_firmware::referee_frames(referee));
      board.advance(10000);
      for (const auto &frame : parser.feed(board.uart())) {
        if (frame.msg_type == sim::mcb_protocol::kPose)
          initial = sim::mcb_protocol::unpack<sim::mcb_protocol::Pose>(frame.payload);
      }
    }
    board.remote(false);
    board.motors();
    if (!initial || board.frames() == 0 || parser.errors().crc8 || parser.errors().crc16)
      throw std::runtime_error("Board failed calibration/UART/CAN bring-up; see " + emulator.directory().string());
    std::cerr << "Type C calibrated; CAN frames=" << board.frames()
              << " start=" << initial->x << ',' << initial->y
              << " logs=" << emulator.directory() << '\n';
    std::fwrite("MCB3", 1, 4, stdout);
    std::fflush(stdout);
    Output output;
    sim::mcb_motor::ProjectileExit exit;
    Input input;
    uint32_t remote_mode = 0;
    uint64_t dropped = 0;
    bool dropping = false;
    while (std::fread(&input, sizeof(input), 1, stdin) == 1) {
      if (!input.cycles || input.cycles > 100 || input.referee_bytes > 4096 || input.mode > 5 ||
          (input.mode & 3) > 1)
        throw std::runtime_error("Type C supports stop and simple auto-drive modes only");
      std::vector<uint8_t> frames(input.referee_bytes);
      if (!frames.empty() && std::fread(frames.data(), 1, frames.size(), stdin) != frames.size())
        throw std::runtime_error("Truncated referee input");
      board.referee(frames);
      std::copy(std::begin(input.readings), std::end(input.readings), readings.begin());
      std::array<double, 6> imu;
      std::copy(std::begin(input.imu), std::end(input.imu), imu.begin());
      board.sensors(readings, imu);
      board.feedback(input.feedback);
      if (input.mode != remote_mode) {
        board.remote((input.mode & 3) == 1, !(input.mode & 4));
        remote_mode = input.mode;
      }
      std::array<uint8_t, 1024> bytes{};
      for (ssize_t count; (count = ::read(uart, bytes.data(), bytes.size())) > 0;)
        board.jetson(bytes.data(), count);
      board.advance(1000 * input.cycles);
      const auto outgoing = board.uart();
      const size_t lost = sim::mcb_firmware::write_pty(uart, outgoing.data(), outgoing.size());
      if (lost && !pty) throw std::runtime_error("UART relay stopped accepting board traffic");
      if (lost && !dropping)
        std::cerr << "Jetson PTY is full: discarding board UART bytes until it is read\n";
      dropped += lost;
      if (!lost && dropping && !outgoing.empty())
        std::cerr << "Jetson PTY accepts board traffic again; " << dropped
                  << " UART bytes discarded so far\n";
      if (!outgoing.empty()) dropping = lost > 0;
      // Feedback is constant within a batch, so its exits belong to the batch's first tick.
      const auto exits = exit.update(input.feedback[2]);
      std::vector<uint32_t> shots(exits, output.time_ms + 1);
      output.time_ms += input.cycles;
      output.motors = board.motors();
      output.shots = shots.size();
      std::fwrite(&output, sizeof(output), 1, stdout);
      if (!shots.empty()) std::fwrite(shots.data(), sizeof(uint32_t), shots.size(), stdout);
      std::fflush(stdout);
    }
    return std::feof(stdin) ? 0 : 2;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
