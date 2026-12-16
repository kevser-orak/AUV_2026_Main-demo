// Copyright 2026 Huma AUV

#include "mini_rov_hw/i2c_bus.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <string>

namespace mini_rov_hw
{

I2cBus::~I2cBus()
{
  close();
}

bool I2cBus::open(const std::string & device, std::string & error)
{
  close();
  fd_ = ::open(device.c_str(), O_RDWR);
  if (fd_ < 0) {
    error = "open(" + device + ") failed: " + std::strerror(errno);
    return false;
  }
  return true;
}

void I2cBus::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  current_address_ = -1;
}

bool I2cBus::set_address(uint8_t address, std::string & error)
{
  if (fd_ < 0) {
    error = "bus not open";
    return false;
  }
  if (current_address_ == static_cast<int>(address)) {
    return true;
  }
  if (::ioctl(fd_, I2C_SLAVE, address) < 0) {
    error = "ioctl(I2C_SLAVE, 0x" + std::to_string(address) + ") failed: " +
      std::strerror(errno);
    return false;
  }
  current_address_ = address;
  return true;
}

bool I2cBus::write_register(uint8_t reg, uint8_t value)
{
  if (fd_ < 0) {
    return false;
  }
  const uint8_t payload[2] = {reg, value};
  return ::write(fd_, payload, sizeof(payload)) == static_cast<ssize_t>(sizeof(payload));
}

bool I2cBus::read_register(uint8_t reg, uint8_t & value)
{
  return read_registers(reg, &value, 1);
}

bool I2cBus::read_registers(uint8_t reg, uint8_t * buffer, std::size_t len)
{
  if (fd_ < 0) {
    return false;
  }
  if (::write(fd_, &reg, 1) != 1) {
    return false;
  }
  return ::read(fd_, buffer, len) == static_cast<ssize_t>(len);
}

}  // namespace mini_rov_hw
