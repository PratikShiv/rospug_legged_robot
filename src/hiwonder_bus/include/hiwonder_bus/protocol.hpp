#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace hiwonder_bus {

enum class Function : std::uint8_t {
  Sys = 0x00,
  Motor = 0x03,
  PwmServo = 0x04,
  BusServo = 0x05,
  Imu = 0x07,
  Kinematics = 0x0B,
};

constexpr std::uint8_t kFrameStart0 = 0xAA;
constexpr std::uint8_t kFrameStart1 = 0x55;
constexpr std::size_t kMaxFramePayload = 64;

struct Frame {
  std::uint8_t function = 0;
  std::vector<std::uint8_t> payload;
};

std::uint8_t crc8(const std::uint8_t* data, std::size_t length);
std::uint8_t crc8(const std::vector<std::uint8_t>& data);
std::vector<std::uint8_t> encode_frame(std::uint8_t function,
                                      const std::vector<std::uint8_t>& payload);

class Decoder {
 public:
  Decoder();
  ~Decoder() = default;

  void reset();
  std::vector<Frame> feed(const std::vector<std::uint8_t>& data);
  std::vector<Frame> feed(const std::uint8_t* data, std::size_t length);

  std::size_t crc_error_count() const noexcept;
  std::size_t dropped_byte_count() const noexcept;

 private:
  std::vector<std::uint8_t> buffer_;
  std::size_t crc_errors_ = 0;
  std::size_t dropped_bytes_ = 0;
};

namespace bus_protocol {

constexpr std::uint16_t kServoCountCenter = 500;
constexpr std::uint16_t kServoCountHalfRange = 500;
constexpr std::uint16_t kServoCountMax = 1000;

std::uint16_t radians_to_counts(double radians,
                                std::uint16_t center = kServoCountCenter,
                                std::uint16_t half_range = kServoCountHalfRange);
double counts_to_radians(std::uint16_t counts,
                         std::uint16_t center = kServoCountCenter,
                         std::uint16_t half_range = kServoCountHalfRange);

std::vector<std::uint8_t> build_set_position_request(
    std::uint16_t duration_ms,
    const std::vector<std::pair<std::uint8_t, std::uint16_t>>& positions);
std::vector<std::uint8_t> build_read_request(std::uint8_t servo_id,
                                            std::uint8_t command);

bool parse_servo_reply(const std::vector<std::uint8_t>& payload,
                       std::uint8_t* servo_id,
                       std::uint8_t* command,
                       std::uint8_t* status,
                       std::vector<std::uint8_t>* body);

}  // namespace bus_protocol

}  // namespace hiwonder_bus
