// Copyright 2026 Huma AUV
//
// Wire protocol shared with the STM32F103 Mini ROV firmware.
//
// Reference: auv_stm @ branch `batarya_telemetry_eklendi_ioc_degisti_minor_fixes`
//            Core/Inc/comm_protocol.h, Core/Src/comm_protocol.c
//
// Frame layout (identical in both directions):
//
//   +------+------+-------------+--------+-----------------+----------+
//   | 0xAA | 0xBB | payload_len | msg_id | payload[len]    | checksum |
//   +------+------+-------------+--------+-----------------+----------+
//     byte0  byte1     byte2      byte3    byte4..4+len-1   last byte
//
//   checksum = (uint8_t) sum of every byte before the checksum itself,
//              i.e. bytes [0, 4+len).
//
// All multi-byte fields are little-endian; both the Cortex-M3 and the Pi run
// little-endian so a raw memcpy of the packed structs is valid on both sides.
// UART is 115200 8N1 (USART2, PA2=TX / PA3=RX on the F103).

#ifndef MINI_ROV_HW__STM32_PROTOCOL_HPP_
#define MINI_ROV_HW__STM32_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace mini_rov_hw::stm32
{

inline constexpr uint8_t kHeaderByte1 = 0xAA;
inline constexpr uint8_t kHeaderByte2 = 0xBB;

// Message IDs (must match comm_protocol.h)
inline constexpr uint8_t kMsgIdTelemetry = 0x01;   // STM32 -> Pi
inline constexpr uint8_t kMsgIdMotorCmd = 0x10;    // Pi -> STM32
inline constexpr uint8_t kMsgIdBatteryReq = 0x20;  // Pi -> STM32 (no payload)
inline constexpr uint8_t kMsgIdBatteryRes = 0x21;  // STM32 -> Pi

inline constexpr std::size_t kHeaderSize = 4;
inline constexpr std::size_t kChecksumSize = 1;
inline constexpr std::size_t kMinFrameSize = kHeaderSize + kChecksumSize;  // 5

// The firmware rejects any frame claiming a total length above this, so we
// mirror the limit to stay bug-compatible with its resynchronisation logic.
inline constexpr std::size_t kMaxFrameSize = 64;

inline constexpr std::size_t kThrusterCount = 4;
inline constexpr std::size_t kBatteryCellCount = 6;

#pragma pack(push, 1)

/// Mirrors MotorCmd_Payload_t. Pi -> STM32.
struct MotorCmdPayload
{
  uint8_t arm_cmd;                                 // 1 = armed, 0 = disarmed
  std::array<float, kThrusterCount> thruster_cmds;  // normalised [-1.0, 1.0]
};

/// Mirrors Telemetry_Payload_t. STM32 -> Pi.
struct TelemetryPayload
{
  std::array<uint32_t, kThrusterCount> esc_erpm;
  uint8_t is_armed;
};

/// Mirrors Battery_Payload_t. STM32 -> Pi.
struct BatteryPayload
{
  std::array<float, kBatteryCellCount> cell_voltages;
};

#pragma pack(pop)

// If any of these fire, the struct layout has diverged from the firmware and
// every frame on the wire would be silently misinterpreted.
static_assert(sizeof(MotorCmdPayload) == 17, "MotorCmdPayload must be 17 packed bytes");
static_assert(sizeof(TelemetryPayload) == 17, "TelemetryPayload must be 17 packed bytes");
static_assert(sizeof(BatteryPayload) == 24, "BatteryPayload must be 24 packed bytes");

/// Sum-of-bytes checksum, truncated to 8 bits (matches Comm_CalculateChecksum).
uint8_t calculate_checksum(const uint8_t * data, std::size_t len);

/// Serialise a MSG_ID_MOTOR_CMD frame (22 bytes).
std::vector<uint8_t> build_motor_cmd(
  const std::array<float, kThrusterCount> & thrust, bool armed);

/// Serialise a MSG_ID_BATTERY_REQ frame (5 bytes, empty payload).
std::vector<uint8_t> build_battery_request();

/// A successfully decoded inbound frame.
struct Frame
{
  uint8_t msg_id{0};
  std::vector<uint8_t> payload;

  /// Reinterpret the payload as telemetry. Only valid when
  /// msg_id == kMsgIdTelemetry and payload.size() == sizeof(TelemetryPayload).
  bool as_telemetry(TelemetryPayload & out) const;

  /// Reinterpret the payload as a battery response. Only valid when
  /// msg_id == kMsgIdBatteryRes and payload.size() == sizeof(BatteryPayload).
  bool as_battery(BatteryPayload & out) const;
};

/// Streaming frame decoder.
///
/// Feed it whatever bytes `read()` returned; it buffers partial frames across
/// calls and resynchronises by discarding one byte at a time on a bad header or
/// checksum, exactly as the firmware's Comm_ParseIncoming() does.
class FrameParser
{
public:
  /// Push raw bytes and return every complete, checksum-valid frame found.
  std::vector<Frame> push(const uint8_t * data, std::size_t len);

  /// Drop any buffered partial frame (use after reopening the serial port).
  void reset();

  /// Frames discarded because of a header mismatch or bad checksum. Useful as a
  /// link-quality metric; a steadily climbing count means noise or a baud
  /// mismatch.
  uint64_t dropped_bytes() const {return dropped_bytes_;}

  std::size_t buffered() const {return buffer_.size();}

private:
  std::vector<uint8_t> buffer_;
  uint64_t dropped_bytes_{0};
};

}  // namespace mini_rov_hw::stm32

#endif  // MINI_ROV_HW__STM32_PROTOCOL_HPP_
