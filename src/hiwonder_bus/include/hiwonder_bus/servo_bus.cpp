#include "hiwonder_bus/servo_bus.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

namespace hiwonder_bus {

ServoBus::ServoBus(ISerialTransport& transport) : transport_(transport) {}

bool ServoBus::open(const std::string& port, int baud_rate) {
  return transport_.open(port, baud_rate);
}

void ServoBus::close() { transport_.close(); }

bool ServoBus::is_open() const { return transport_.is_open(); }

void ServoBus::reset_stats() {
  stats_ = ServoBusStats{};
  decoder_.reset();
}

bool ServoBus::request(std::uint8_t function,
                      const std::vector<std::uint8_t>& payload,
                      std::vector<std::uint8_t>* reply,
                      std::chrono::microseconds timeout) {
  const std::vector<std::uint8_t> frame = encode_frame(function, payload);
  if (transport_.write(frame) != frame.size()) {
    return false;
  }

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    std::vector<std::uint8_t> raw;
    const std::size_t bytes_read = transport_.read(raw, std::chrono::microseconds(1500));
    if (bytes_read == 0) {
      continue;
    }

    const auto decoded = decoder_.feed(raw);
    stats_.frames_seen += decoded.size();
    stats_.crc_errors = decoder_.crc_error_count();

    std::vector<std::uint8_t> matching_reply;
    bool has_matching_reply = false;
    for (const auto& frame_item : decoded) {
      if (frame_item.function == static_cast<std::uint8_t>(Function::Sys) &&
          frame_item.payload.size() == 3 && frame_item.payload[0] == 0x04u) {
        const std::uint16_t millivolts =
            static_cast<std::uint16_t>(frame_item.payload[1]) |
            (static_cast<std::uint16_t>(frame_item.payload[2]) << 8);
        battery_voltage_ = static_cast<double>(millivolts) / 1000.0;
        last_battery_report_ = std::chrono::steady_clock::now();
        continue;
      }
      if (frame_item.function == static_cast<std::uint8_t>(Function::Imu)) {
        continue;
      }
      if (frame_item.function != function) {
        ++stats_.stale_replies;
        continue;
      }
      if (function == static_cast<std::uint8_t>(Function::BusServo) &&
          payload.size() >= 2 && payload[0] == 0x05u &&
          (frame_item.payload.size() < 3 ||
           frame_item.payload[0] != payload[1] ||
           frame_item.payload[1] != payload[0])) {
        ++stats_.stale_replies;
        continue;
      }
      matching_reply = frame_item.payload;
      has_matching_reply = true;
    }

    if (has_matching_reply) {
      if (reply != nullptr) {
        *reply = std::move(matching_reply);
      }
      return true;
    }
  }

  ++stats_.timeouts;
  return false;
}

bool ServoBus::battery_voltage(double* volts, std::chrono::seconds max_age) const {
  if (last_battery_report_ == std::chrono::steady_clock::time_point{} ||
      std::chrono::steady_clock::now() - last_battery_report_ > max_age) {
    return false;
  }
  if (volts != nullptr) {
    *volts = battery_voltage_;
  }
  return true;
}

bool ServoBus::send_command(std::uint8_t function,
                            const std::vector<std::uint8_t>& payload) {
  const std::vector<std::uint8_t> frame = encode_frame(function, payload);
  return transport_.write(frame) == frame.size();
}

bool ServoBus::send_position(std::uint16_t duration_ms,
                             const std::vector<std::pair<std::uint8_t, std::uint16_t>>& positions,
                             std::chrono::microseconds timeout) {
  std::vector<std::uint8_t> request_payload = bus_protocol::build_set_position_request(duration_ms, positions);
  std::vector<std::uint8_t> reply;
  return request(static_cast<std::uint8_t>(Function::BusServo), request_payload, &reply, timeout);
}

bool ServoBus::set_servo_target_radians(std::uint8_t servo_id,
                                        double radians,
                                        std::uint16_t duration_ms,
                                        std::chrono::microseconds timeout) {
  const std::uint16_t counts = bus_protocol::radians_to_counts(radians);
  return send_position(duration_ms, {{servo_id, counts}}, timeout);
}

bool ServoBus::read_position(std::uint8_t servo_id,
                             std::uint16_t* counts,
                             std::chrono::microseconds timeout) {
  std::vector<std::uint8_t> payload = bus_protocol::build_read_request(servo_id, 0x05u);
  std::vector<std::uint8_t> reply;
  if (!request(static_cast<std::uint8_t>(Function::BusServo), payload, &reply, timeout)) {
    return false;
  }

  if (reply.size() < 5) {
    return false;
  }

  const std::uint8_t read_id = reply[0];
  const std::uint8_t command = reply[1];
  const std::uint8_t status = reply[2];
  if (read_id != servo_id || command != 0x05u || status != 0u) {
    return false;
  }

  const std::uint16_t position = static_cast<std::uint16_t>(reply[3]) |
                                (static_cast<std::uint16_t>(reply[4]) << 8);
  if (counts != nullptr) {
    *counts = position;
  }
  return true;
}

}  // namespace hiwonder_bus
