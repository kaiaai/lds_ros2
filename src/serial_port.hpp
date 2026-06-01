// Copyright 2026 KAIA.AI, MAKERSPET.COM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

// Minimal blocking serial port wrapper (termios). Reads the LiDAR scan stream
// and, for the LD14P, writes motor command frames on the same UART.
#pragma once

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

namespace lds_ros2
{

class SerialPort
{
public:
  SerialPort(const std::string & device, int baud)
  {
    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0) {
      throw std::runtime_error(
        "cannot open serial port '" + device + "': " + std::strerror(errno));
    }

    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (::tcgetattr(fd_, &tty) != 0) {
      const std::string e = std::strerror(errno);
      ::close(fd_);
      throw std::runtime_error("tcgetattr failed on '" + device + "': " + e);
    }

    const speed_t speed = baud_to_speed(baud);
    ::cfsetispeed(&tty, speed);
    ::cfsetospeed(&tty, speed);
    ::cfmakeraw(&tty);                  // 8N1, no flow control, no echo
    tty.c_cflag |= (CLOCAL | CREAD);    // ignore modem lines, enable receiver
    tty.c_cc[VMIN] = 0;                 // non-canonical: return when data or
    tty.c_cc[VTIME] = 1;                // 0.1 s elapses (whichever first)

    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
      const std::string e = std::strerror(errno);
      ::close(fd_);
      throw std::runtime_error("tcsetattr failed on '" + device + "': " + e);
    }
    ::tcflush(fd_, TCIOFLUSH);
  }

  ~SerialPort()
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // Blocking read of up to size bytes (returns 0 on the VTIME timeout).
  ssize_t read(uint8_t * buf, size_t size)
  {
    const ssize_t n = ::read(fd_, buf, size);
    return n < 0 ? 0 : n;
  }

  void write(const uint8_t * buf, size_t size)
  {
    ssize_t off = 0;
    while (off < static_cast<ssize_t>(size)) {
      const ssize_t n = ::write(fd_, buf + off, size - off);
      if (n <= 0) {
        break;
      }
      off += n;
    }
    ::tcdrain(fd_);
  }

private:
  static speed_t baud_to_speed(int baud)
  {
    switch (baud) {
      case 9600:   return B9600;
      case 19200:  return B19200;
      case 38400:  return B38400;
      case 57600:  return B57600;
      case 115200: return B115200;
      case 230400: return B230400;
      case 460800: return B460800;
      case 921600: return B921600;
      default:
        throw std::runtime_error(
          "unsupported baud rate " + std::to_string(baud) +
          " (use 115200, 230400, ...)");
    }
  }

  int fd_ = -1;
};

}  // namespace lds_ros2
