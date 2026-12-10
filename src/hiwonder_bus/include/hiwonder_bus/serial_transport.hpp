#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace hiwonder_bus {

class ISerialTransport {
 public:
  virtual ~ISerialTransport() = default;

  virtual bool open(const std::string& port, int baud_rate = 500000) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;
  virtual std::size_t write(const std::vector<std::uint8_t>& data) = 0;
  virtual std::size_t read(std::vector<std::uint8_t>& buffer,
                          std::chrono::microseconds timeout) = 0;
};

class SerialTransport : public ISerialTransport {
 public:
  SerialTransport();
  explicit SerialTransport(const std::string& port, int baud_rate = 500000);
  ~SerialTransport() override;

  bool open(const std::string& port, int baud_rate = 500000) override;
  void close() override;
  bool is_open() const override;

  std::size_t write(const std::vector<std::uint8_t>& data) override;
  std::size_t read(std::vector<std::uint8_t>& buffer,
                   std::chrono::microseconds timeout) override;

  const std::string& port() const noexcept;
  int baud_rate() const noexcept;

 private:
  bool configure_port(int baud_rate);

  int fd_ = -1;
  std::string port_;
  int baud_rate_ = 500000;
  bool exclusive_lock_ = false;
};

}  // namespace hiwonder_bus
