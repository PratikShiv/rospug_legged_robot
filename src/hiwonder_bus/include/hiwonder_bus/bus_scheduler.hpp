#pragma once

#include "hiwonder_bus/servo_bus.hpp"

#include <chrono>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hiwonder_bus {

struct ServoChannel {
  std::uint8_t id = 0;
  double target_radians = 0.0;
  double current_radians = 0.0;
  double velocity_radians_per_second = 0.0;
  std::uint16_t target_counts = bus_protocol::kServoCountCenter;
  std::uint16_t current_counts = 0;
  std::chrono::steady_clock::time_point last_seen{};
  std::uint32_t timeouts = 0;
  std::uint32_t crc_errors = 0;
  bool torque_enabled = true;
  bool feedback_valid = false;

  bool healthy() const noexcept { return feedback_valid && timeouts < 3u; }
};

class BusScheduler {
 public:
  explicit BusScheduler(ServoBus& bus);

  void add_channel(std::uint8_t servo_id);
  void set_target_radians(std::uint8_t servo_id, double radians);
  void set_target_counts(std::uint8_t servo_id, std::uint16_t counts);
  std::vector<std::pair<std::uint8_t, std::uint16_t>> pending_positions(std::uint16_t duration_ms) const;

  bool refresh_state();
  bool cycle(std::uint16_t duration_ms = 10);

  const std::vector<ServoChannel>& channels() const noexcept { return channels_; }

 private:
  ServoBus* bus_ = nullptr;
  std::vector<ServoChannel> channels_;
  std::unordered_map<std::uint8_t, std::size_t> channel_index_;
};

}  // namespace hiwonder_bus
