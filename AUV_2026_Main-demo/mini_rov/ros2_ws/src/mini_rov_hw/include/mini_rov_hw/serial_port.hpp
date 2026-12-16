// Copyright 2026 Huma AUV
//
// Minimal blocking-free termios serial wrapper.
//
// Works against both a real UART (/dev/ttyAMA0 on the Pi) and a pseudo-terminal,
// which is what `tools/stm32_simulator.py` hands us during hardware-free tests.

#ifndef MINI_ROV_HW__SERIAL_PORT_HPP_
#define MINI_ROV_HW__SERIAL_PORT_HPP_

#include <cstdint>
#include <cstddef>
#include <string>

namespace mini_rov_hw
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// Open `device` at `baudrate` in raw 8N1 mode, non-blocking.
  /// Returns false and fills `error` on failure.
  bool open(const std::string & device, int baudrate, std::string & error);

  void close();

  bool is_open() const {return fd_ >= 0;}

  /// Read up to `len` bytes. Returns the count read, 0 if nothing was available,
  /// or -1 on a genuine error (the caller should then reopen the port).
  ssize_t read(uint8_t * buffer, std::size_t len);

  /// Write the whole buffer. Returns false on error or short write.
  bool write(const uint8_t * data, std::size_t len);

  /// Discard anything sitting in the kernel input queue.
  void flush_input();

private:
  int fd_{-1};
};

}  // namespace mini_rov_hw

#endif  // MINI_ROV_HW__SERIAL_PORT_HPP_
