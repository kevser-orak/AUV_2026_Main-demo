// Copyright 2026 Huma AUV

#include "mini_rov_hw/serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <string>

namespace mini_rov_hw
{

namespace
{

speed_t to_speed_t(int baudrate)
{
  switch (baudrate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return 0;
  }
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & device, int baudrate, std::string & error)
{
  close();

  const speed_t speed = to_speed_t(baudrate);
  if (speed == 0) {
    error = "unsupported baudrate: " + std::to_string(baudrate);
    return false;
  }

  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    error = "open(" + device + ") failed: " + std::strerror(errno);
    return false;
  }

  termios tty{};
  if (::tcgetattr(fd_, &tty) != 0) {
    error = "tcgetattr failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  ::cfmakeraw(&tty);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  tty.c_cflag |= (CLOCAL | CREAD);   // ignore modem lines, enable receiver
  tty.c_cflag &= ~CSTOPB;            // 1 stop bit
  tty.c_cflag &= ~PARENB;            // no parity
  tty.c_cflag &= ~CRTSCTS;           // no hardware flow control
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;                // 8 data bits

  // Pure non-blocking reads; the node polls on its own timer.
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error = "tcsetattr failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  flush_input();
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

ssize_t SerialPort::read(uint8_t * buffer, std::size_t len)
{
  if (fd_ < 0) {
    return -1;
  }
  const ssize_t n = ::read(fd_, buffer, len);
  if (n < 0) {
    // No data right now is normal for a non-blocking fd, not a failure.
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;
    }
    return -1;
  }
  return n;
}

bool SerialPort::write(const uint8_t * data, std::size_t len)
{
  if (fd_ < 0) {
    return false;
  }
  std::size_t written = 0;
  while (written < len) {
    const ssize_t n = ::write(fd_, data + written, len - written);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        // Output buffer full. At 115200 with our ~1.5 kB/s duty cycle this
        // should not happen; dropping the frame is safer than blocking the
        // control loop, and the next cycle sends a fresher command anyway.
        return false;
      }
      return false;
    }
    written += static_cast<std::size_t>(n);
  }
  return true;
}

void SerialPort::flush_input()
{
  if (fd_ >= 0) {
    ::tcflush(fd_, TCIFLUSH);
  }
}

}  // namespace mini_rov_hw
