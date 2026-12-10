#include "hiwonder_bus/serial_transport.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <chrono>

namespace hiwonder_bus {

namespace {

int baud_to_termios(int baud_rate) {
  switch (baud_rate) {
    case 1200:
      return B1200;
    case 2400:
      return B2400;
    case 4800:
      return B4800;
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 500000:
      return B500000;
    case 921600:
      return B921600;
    default:
      return B115200;
  }
}

}  // namespace

SerialTransport::SerialTransport() = default;

SerialTransport::SerialTransport(const std::string& port, int baud_rate) {
  open(port, baud_rate);
}

SerialTransport::~SerialTransport() { close(); }

bool SerialTransport::open(const std::string& port, int baud_rate) {
  close();
  port_ = port;
  baud_rate_ = baud_rate;

  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC, 0666);
  if (fd_ < 0) {
    return false;
  }

  if (flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  exclusive_lock_ = true;

  if (!configure_port(baud_rate_)) {
    close();
    return false;
  }

  return true;
}

void SerialTransport::close() {
  if (fd_ >= 0) {
    if (exclusive_lock_) {
      flock(fd_, LOCK_UN);
    }
    ::close(fd_);
    fd_ = -1;
    exclusive_lock_ = false;
  }
}

bool SerialTransport::is_open() const { return fd_ >= 0; }

std::size_t SerialTransport::write(const std::vector<std::uint8_t>& data) {
  if (!is_open() || data.empty()) {
    return 0;
  }

  std::size_t total_written = 0;
  while (total_written < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + total_written,
                              data.size() - total_written);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      return total_written;
    }
    total_written += static_cast<std::size_t>(n);
  }
  return total_written;
}

std::size_t SerialTransport::read(std::vector<std::uint8_t>& buffer,
                                 std::chrono::microseconds timeout) {
  buffer.clear();
  if (!is_open()) {
    return 0;
  }

  std::vector<std::uint8_t> chunk(1024);
  std::size_t total = 0;
  const auto start = std::chrono::steady_clock::now();

  while (true) {
    const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start);
    if (elapsed >= timeout) {
      break;
    }

    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd_, &rfds);

    const auto remaining_us = std::chrono::duration_cast<std::chrono::microseconds>(timeout - elapsed);
    struct timeval tv {
      static_cast<time_t>(remaining_us.count() / 1000000ULL),
      static_cast<suseconds_t>(remaining_us.count() % 1000000ULL)
    };

    const int ready = select(fd_ + 1, &rfds, nullptr, nullptr, &tv);
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      break;
    }
    if (ready == 0) {
      break;
    }

    const ssize_t n = ::read(fd_, chunk.data(), chunk.size());
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      break;
    }
    if (n == 0) {
      break;
    }
    buffer.insert(buffer.end(), chunk.begin(), chunk.begin() + n);
    total += static_cast<std::size_t>(n);
  }

  return total;
}

const std::string& SerialTransport::port() const noexcept { return port_; }

int SerialTransport::baud_rate() const noexcept { return baud_rate_; }

bool SerialTransport::configure_port(int baud_rate) {
  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) {
    return false;
  }

  cfsetispeed(&tty, baud_to_termios(baud_rate));
  cfsetospeed(&tty, baud_to_termios(baud_rate));

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;    // 8N1
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
  tty.c_oflag &= ~OPOST;
  tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    return false;
  }
  return true;
}

}  // namespace hiwonder_bus
