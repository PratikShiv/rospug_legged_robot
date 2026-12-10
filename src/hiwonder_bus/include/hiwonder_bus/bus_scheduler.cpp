#include "hiwonder_bus/bus_scheduler.hpp"

#include <chrono>
#include <cstdint>

namespace hiwonder_bus {

BusScheduler::BusScheduler(ServoBus& bus) : bus_(&bus) {}

void BusScheduler::add_channel(std::uint8_t servo_id) {
  if (channel_index_.find(servo_id) != channel_index_.end()) {
    return;
  }
  channels_.push_back(ServoChannel{servo_id});
  channel_index_[servo_id] = channels_.size() - 1u;
}

void BusScheduler::set_target_radians(std::uint8_t servo_id, double radians) {
  const auto it = channel_index_.find(servo_id);
  if (it == channel_index_.end()) {
    return;
  }
  channels_[it->second].target_radians = radians;
  channels_[it->second].target_counts = bus_protocol::radians_to_counts(radians);
}

void BusScheduler::set_target_counts(std::uint8_t servo_id, std::uint16_t counts) {
  const auto it = channel_index_.find(servo_id);
  if (it == channel_index_.end()) {
    return;
  }
  channels_[it->second].target_radians = bus_protocol::counts_to_radians(counts);
  channels_[it->second].target_counts = counts;
}

std::vector<std::pair<std::uint8_t, std::uint16_t>> BusScheduler::pending_positions(
    std::uint16_t duration_ms) const {
  std::vector<std::pair<std::uint8_t, std::uint16_t>> out;
  out.reserve(channels_.size());
  for (const auto& channel : channels_) {
    out.emplace_back(channel.id, channel.target_counts);
  }
  (void)duration_ms;
  return out;
}

bool BusScheduler::refresh_state() {
  if (bus_ == nullptr) {
    return false;
  }

  for (auto& channel : channels_) {
    std::uint16_t counts = 0;
    if (bus_->read_position(channel.id, &counts, std::chrono::milliseconds(100))) {
      const auto now = std::chrono::steady_clock::now();
      const double current_radians = bus_protocol::counts_to_radians(counts);
      if (channel.feedback_valid) {
        const double elapsed_seconds =
            std::chrono::duration<double>(now - channel.last_seen).count();
        if (elapsed_seconds > 0.0) {
          channel.velocity_radians_per_second =
              (current_radians - channel.current_radians) / elapsed_seconds;
        }
      } else {
        channel.velocity_radians_per_second = 0.0;
      }
      channel.current_counts = counts;
      channel.current_radians = current_radians;
      channel.last_seen = now;
      channel.timeouts = 0;
      channel.feedback_valid = true;
    } else {
      ++channel.timeouts;
    }
  }
  return !channels_.empty();
}

bool BusScheduler::cycle(std::uint16_t duration_ms) {
  if (bus_ == nullptr || channels_.empty()) {
    return false;
  }

  std::vector<std::pair<std::uint8_t, std::uint16_t>> positions;
  positions.reserve(channels_.size());
  for (const auto& channel : channels_) {
    positions.emplace_back(channel.id, channel.target_counts);
  }
  return bus_->send_position(duration_ms, positions, std::chrono::milliseconds(25));
}

}  // namespace hiwonder_bus
