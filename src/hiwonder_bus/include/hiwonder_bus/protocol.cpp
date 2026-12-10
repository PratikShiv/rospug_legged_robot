#include "hiwonder_bus/protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>

namespace hiwonder_bus {

namespace {

constexpr std::uint8_t kCrc8Polynomial = 0x8C;

}  // namespace

std::uint8_t crc8(const std::uint8_t* data, std::size_t length) {
  std::uint8_t crc = 0;
  for (std::size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (std::size_t bit = 0; bit < 8; ++bit) {
      if ((crc & 0x01u) != 0u) {
        crc = static_cast<std::uint8_t>((crc >> 1) ^ kCrc8Polynomial);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

std::uint8_t crc8(const std::vector<std::uint8_t>& data) {
  return crc8(data.data(), data.size());
}

std::vector<std::uint8_t> encode_frame(std::uint8_t function,
                                      const std::vector<std::uint8_t>& payload) {
  std::vector<std::uint8_t> frame;
  frame.reserve(5 + payload.size());
  frame.push_back(kFrameStart0);
  frame.push_back(kFrameStart1);
  frame.push_back(function);
  frame.push_back(static_cast<std::uint8_t>(payload.size()));
  frame.insert(frame.end(), payload.begin(), payload.end());
  frame.push_back(crc8(frame.data() + 2, frame.size() - 2));
  return frame;
}

Decoder::Decoder() = default;

void Decoder::reset() {
  buffer_.clear();
  crc_errors_ = 0;
  dropped_bytes_ = 0;
}

std::vector<Frame> Decoder::feed(const std::vector<std::uint8_t>& data) {
  return feed(data.data(), data.size());
}

std::vector<Frame> Decoder::feed(const std::uint8_t* data, std::size_t length) {
  if (data == nullptr || length == 0) {
    return {};
  }

  buffer_.insert(buffer_.end(), data, data + length);
  std::vector<Frame> out;

  while (true) {
    const auto start = std::find(buffer_.begin(), buffer_.end(), kFrameStart0);
    if (start == buffer_.end()) {
      if (!buffer_.empty()) {
        dropped_bytes_ += buffer_.size();
      }
      buffer_.clear();
      return out;
    }

    const auto start1 = std::next(start);
    if (start1 == buffer_.end() || *start1 != kFrameStart1) {
      buffer_.erase(buffer_.begin(), std::next(start));
      dropped_bytes_ += 1;
      continue;
    }

    const std::size_t start_index = static_cast<std::size_t>(std::distance(buffer_.begin(), start));
    if (buffer_.size() - start_index < 5) {
      return out;
    }

    const std::uint8_t function = buffer_[start_index + 2];
    const std::uint8_t payload_length = buffer_[start_index + 3];
    const std::size_t total_length = 5u + payload_length;
    if (buffer_.size() - start_index < total_length) {
      return out;
    }

    const std::uint8_t* frame_ptr = buffer_.data() + start_index;
    const std::vector<std::uint8_t> frame(frame_ptr, frame_ptr + total_length);
    const std::uint8_t expected_crc = frame[total_length - 1];
    const std::uint8_t actual_crc = crc8(frame.data() + 2, total_length - 3);

    if (actual_crc == expected_crc) {
      out.push_back({function, std::vector<std::uint8_t>(frame.begin() + 4, frame.begin() + 4 + payload_length)});
      buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(start_index + total_length));
      continue;
    }

    ++crc_errors_;
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(start_index + 2));
    dropped_bytes_ += 2;
  }
}

std::size_t Decoder::crc_error_count() const noexcept { return crc_errors_; }

std::size_t Decoder::dropped_byte_count() const noexcept { return dropped_bytes_; }

namespace bus_protocol {

std::uint16_t radians_to_counts(double radians,
                                std::uint16_t center,
                                std::uint16_t half_range) {
  if (half_range == 0) {
    return center;
  }

  const double normalized = std::clamp(radians / (M_PI / 2.0), -1.0, 1.0);
  const double raw = center + normalized * static_cast<double>(half_range);
  const double rounded = std::round(raw);
  return static_cast<std::uint16_t>(std::clamp(rounded, 0.0, static_cast<double>(kServoCountMax)));
}

double counts_to_radians(std::uint16_t counts,
                         std::uint16_t center,
                         std::uint16_t half_range) {
  if (half_range == 0) {
    return 0.0;
  }

  const double normalized = (static_cast<double>(counts) - static_cast<double>(center)) /
                           static_cast<double>(half_range);
  return normalized * (M_PI / 2.0);
}

std::vector<std::uint8_t> build_set_position_request(
    std::uint16_t duration_ms,
    const std::vector<std::pair<std::uint8_t, std::uint16_t>>& positions) {
  std::vector<std::uint8_t> request;
  request.reserve(4 + positions.size() * 3);
  request.push_back(0x01);
  request.push_back(static_cast<std::uint8_t>(duration_ms & 0xFFu));
  request.push_back(static_cast<std::uint8_t>((duration_ms >> 8) & 0xFFu));
  request.push_back(static_cast<std::uint8_t>(positions.size()));

  for (const auto& item : positions) {
    request.push_back(item.first);
    request.push_back(static_cast<std::uint8_t>(item.second & 0xFFu));
    request.push_back(static_cast<std::uint8_t>((item.second >> 8) & 0xFFu));
  }
  return request;
}

std::vector<std::uint8_t> build_read_request(std::uint8_t servo_id,
                                            std::uint8_t command) {
  return {command, servo_id};
}

bool parse_servo_reply(const std::vector<std::uint8_t>& payload,
                       std::uint8_t* servo_id,
                       std::uint8_t* command,
                       std::uint8_t* status,
                       std::vector<std::uint8_t>* body) {
  if (payload.size() < 4) {
    return false;
  }

  if (servo_id != nullptr) {
    *servo_id = payload[0];
  }
  if (command != nullptr) {
    *command = payload[1];
  }
  if (status != nullptr) {
    *status = payload[2];
  }
  if (body != nullptr) {
    body->assign(payload.begin() + 3, payload.end());
  }
  return true;
}

}  // namespace bus_protocol

}  // namespace hiwonder_bus
