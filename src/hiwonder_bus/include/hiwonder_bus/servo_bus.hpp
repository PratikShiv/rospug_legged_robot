#pragma once

#include "hiwonder_bus/protocol.hpp"
#include "hiwonder_bus/serial_transport.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace hiwonder_bus {

struct ServoBusStats {
  std::size_t timeouts = 0;
  std::size_t crc_errors = 0;
  std::size_t stale_replies = 0;
  std::size_t frames_seen = 0;
};

class ServoBus {
 public:
  explicit ServoBus(ISerialTransport& transport);
  ServoBus(const ServoBus&) = delete;
  ServoBus& operator=(const ServoBus&) = delete;

  bool open(const std::string& port, int baud_rate = 500000);
  void close();
  bool is_open() const;

  bool request(std::uint8_t function,
               const std::vector<std::uint8_t>& payload,
               std::vector<std::uint8_t>* reply,
               std::chrono::microseconds timeout = std::chrono::milliseconds(25));

  bool send_command(std::uint8_t function,
                    const std::vector<std::uint8_t>& payload);

  bool send_position(std::uint16_t duration_ms,
                     const std::vector<std::pair<std::uint8_t, std::uint16_t>>& positions,
                     std::chrono::microseconds timeout = std::chrono::milliseconds(25));

  bool set_servo_target_radians(std::uint8_t servo_id,
                                double radians,
                                std::uint16_t duration_ms = 10,
                                std::chrono::microseconds timeout = std::chrono::milliseconds(25));

  bool read_position(std::uint8_t servo_id,
                     std::uint16_t* counts,
                     std::chrono::microseconds timeout = std::chrono::milliseconds(100));

  bool battery_voltage(double* volts,
                       std::chrono::seconds max_age = std::chrono::seconds(3)) const;

  const ServoBusStats& stats() const noexcept { return stats_; }
  void reset_stats();

 private:
  ISerialTransport& transport_;
  Decoder decoder_;
  ServoBusStats stats_;
  double battery_voltage_ = 0.0;
  std::chrono::steady_clock::time_point last_battery_report_{};
};

}  // namespace hiwonder_bus
