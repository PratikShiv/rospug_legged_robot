#include "hiwonder_bus/bus_scheduler.hpp"
#include "hiwonder_bus/servo_bus.hpp"

#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace {

void print_usage(const char* argv0) {
  std::cerr << "Usage: " << argv0 << " [--port /dev/ttyTHS1] [--baud 500000] [--servo 1] [--angle 0.25]\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string port = "/dev/ttyTHS1";
  int baud = 500000;
  int servo_id = -1;
  double angle = 0.0;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--port" && i + 1 < argc) {
      port = argv[++i];
    } else if (arg == "--baud" && i + 1 < argc) {
      baud = std::stoi(argv[++i]);
    } else if (arg == "--servo" && i + 1 < argc) {
      servo_id = std::stoi(argv[++i]);
    } else if (arg == "--angle" && i + 1 < argc) {
      angle = std::stod(argv[++i]);
    } else if (arg == "--help") {
      print_usage(argv[0]);
      return 0;
    } else {
      print_usage(argv[0]);
      return 1;
    }
  }

  hiwonder_bus::SerialTransport serial;
  if (!serial.open(port, baud)) {
    std::cerr << "Failed to open serial port " << port << " at baud " << baud << "\n";
    return 2;
  }

  hiwonder_bus::ServoBus bus(serial);
  if (servo_id >= 0) {
    const bool ok = bus.set_servo_target_radians(static_cast<std::uint8_t>(servo_id), angle, 25);
    std::cout << "Set servo " << servo_id << " to angle " << angle << " rad: " << (ok ? "OK" : "FAIL") << "\n";
    return ok ? 0 : 3;
  }

  std::cout << "Connected to " << port << " at " << baud << " baud.\n";
  for (std::uint8_t id = 1; id <= 12; ++id) {
    std::uint16_t count = 0;
    if (bus.read_position(id, &count, std::chrono::milliseconds(100))) {
      std::cout << "Servo " << static_cast<int>(id) << ": count=" << count
                << " rad=" << hiwonder_bus::bus_protocol::counts_to_radians(count) << "\n";
    } else {
      std::cout << "Servo " << static_cast<int>(id) << ": no valid feedback\n";
    }
  }

  const auto& stats = bus.stats();
  std::cout << "Bus stats: timeouts=" << stats.timeouts
            << " crc_errors=" << stats.crc_errors
            << " stale_replies=" << stats.stale_replies << "\n";
  return 0;
}
