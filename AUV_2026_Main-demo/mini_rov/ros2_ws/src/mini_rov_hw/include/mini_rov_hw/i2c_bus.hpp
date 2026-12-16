// Copyright 2026 Huma AUV
//
// Thin wrapper over Linux /dev/i2c-N. Uses plain read()/write() with an
// I2C_SLAVE ioctl rather than SMBus helpers, so it needs no libi2c-dev.

#ifndef MINI_ROV_HW__I2C_BUS_HPP_
#define MINI_ROV_HW__I2C_BUS_HPP_

#include <cstdint>
#include <cstddef>
#include <string>

namespace mini_rov_hw
{

class I2cBus
{
public:
  I2cBus() = default;
  ~I2cBus();

  I2cBus(const I2cBus &) = delete;
  I2cBus & operator=(const I2cBus &) = delete;

  bool open(const std::string & device, std::string & error);
  void close();
  bool is_open() const {return fd_ >= 0;}

  /// Select the 7-bit slave address for subsequent transfers.
  bool set_address(uint8_t address, std::string & error);

  bool write_register(uint8_t reg, uint8_t value);
  bool read_register(uint8_t reg, uint8_t & value);

  /// Sequential burst read starting at `reg`.
  bool read_registers(uint8_t reg, uint8_t * buffer, std::size_t len);

private:
  int fd_{-1};
  int current_address_{-1};
};

}  // namespace mini_rov_hw

#endif  // MINI_ROV_HW__I2C_BUS_HPP_
