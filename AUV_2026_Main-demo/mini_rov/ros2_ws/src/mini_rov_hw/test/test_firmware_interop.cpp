// Copyright 2026 Huma AUV
//
// Interoperability test between the Pi-side codec and the REAL STM32F103
// firmware source.
//
// This compiles `mini_rov/stm32f103/Core/Src/comm_protocol.c` - the exact file
// that runs on the microcontroller - into the test binary and runs frames
// through both implementations in both directions. Testing our own codec
// against our own expectations can only prove we are self-consistent; this
// proves the two ends of the wire actually agree.
//
// If someone edits the firmware protocol without updating the Pi (or vice
// versa), this test fails immediately instead of the ROV misbehaving in water.

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

#include "mini_rov_hw/stm32_protocol.hpp"

extern "C" {
#include "comm_protocol.h"  // NOLINT(build/include_subdir) - firmware tree
}

using mini_rov_hw::stm32::BatteryPayload;
using mini_rov_hw::stm32::FrameParser;
using mini_rov_hw::stm32::TelemetryPayload;
using mini_rov_hw::stm32::build_battery_request;
using mini_rov_hw::stm32::build_motor_cmd;
using mini_rov_hw::stm32::calculate_checksum;

namespace
{

/// Push a Pi-built frame through the firmware's ring buffer and parser.
/// Returns true if the firmware accepted a packet.
bool feed_firmware(
  const std::vector<uint8_t> & frame, MotorCmd_Payload_t & cmd, bool & battery_req)
{
  for (const uint8_t byte : frame) {
    Comm_RxRingBuffer_Push(byte);
  }
  return Comm_ParseIncoming(&cmd, &battery_req);
}

/// Drain any residue so a malformed-frame test cannot leak into the next one.
/// The firmware's ring buffer is a file-static, so state persists between tests.
void drain_firmware()
{
  MotorCmd_Payload_t cmd{};
  bool battery_req = false;
  for (int i = 0; i < 64 && Comm_ParseIncoming(&cmd, &battery_req); ++i) {
  }
  // Push a full frame's worth of zeros to flush any partial header, then parse
  // it away. Zeros can never form a valid header (0xAA 0xBB).
  for (int i = 0; i < 128; ++i) {
    Comm_RxRingBuffer_Push(0x00);
  }
  for (int i = 0; i < 64 && Comm_ParseIncoming(&cmd, &battery_req); ++i) {
  }
}

class FirmwareInterop : public ::testing::Test
{
protected:
  void SetUp() override {drain_firmware();}
  void TearDown() override {drain_firmware();}
};

}  // namespace

// ---------------------------------------------------------------------------
// Pi -> STM32
// ---------------------------------------------------------------------------

TEST_F(FirmwareInterop, ChecksumsAgree)
{
  const uint8_t data[] = {0xAA, 0xBB, 0x11, 0x10, 0x01, 0x23, 0x45};
  EXPECT_EQ(
    calculate_checksum(data, sizeof(data)),
    Comm_CalculateChecksum(data, sizeof(data)));
}

TEST_F(FirmwareInterop, FirmwareDecodesOurMotorCommand)
{
  const std::array<float, 4> thrust{{0.3f, 0.7f, -0.25f, 0.0f}};
  const auto frame = build_motor_cmd(thrust, true);

  MotorCmd_Payload_t cmd{};
  bool battery_req = false;
  ASSERT_TRUE(feed_firmware(frame, cmd, battery_req));

  EXPECT_FALSE(battery_req);
  EXPECT_EQ(cmd.arm_cmd, 1u);
  for (int i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(cmd.thruster_cmds[i], thrust[static_cast<std::size_t>(i)])
      << "motor " << i;
  }
}

TEST_F(FirmwareInterop, FirmwareSeesOurDisarm)
{
  const auto frame = build_motor_cmd({{1.0f, 1.0f, 1.0f, 1.0f}}, false);

  MotorCmd_Payload_t cmd{};
  bool battery_req = false;
  ASSERT_TRUE(feed_firmware(frame, cmd, battery_req));
  EXPECT_EQ(cmd.arm_cmd, 0u);
}

TEST_F(FirmwareInterop, FirmwareRecognisesOurBatteryRequest)
{
  const auto frame = build_battery_request();

  MotorCmd_Payload_t cmd{};
  bool battery_req = false;
  ASSERT_TRUE(feed_firmware(frame, cmd, battery_req));
  EXPECT_TRUE(battery_req);
}

TEST_F(FirmwareInterop, FirmwareRejectsACorruptedFrameFromUs)
{
  auto frame = build_motor_cmd({{0.5f, 0.5f, 0.5f, 0.5f}}, true);
  frame[10] ^= 0xFF;  // flip a payload bit; checksum no longer matches

  MotorCmd_Payload_t cmd{};
  bool battery_req = false;
  EXPECT_FALSE(feed_firmware(frame, cmd, battery_req));
}

TEST_F(FirmwareInterop, FirmwareResynchronisesAfterLineNoise)
{
  MotorCmd_Payload_t cmd{};
  bool battery_req = false;

  for (const uint8_t noise : {0x00, 0xFF, 0xAA, 0x13}) {
    Comm_RxRingBuffer_Push(noise);
  }
  const auto frame = build_motor_cmd({{0.1f, 0.2f, 0.3f, 0.4f}}, true);
  ASSERT_TRUE(feed_firmware(frame, cmd, battery_req));
  EXPECT_FLOAT_EQ(cmd.thruster_cmds[0], 0.1f);
}

TEST_F(FirmwareInterop, OurClampingMatchesWhatTheFirmwareWouldApply)
{
  // We clamp before transmitting; the firmware clamps again on receipt. Both
  // must land on the same value, or logs and reality disagree.
  const auto frame = build_motor_cmd({{5.0f, -5.0f, 0.0f, 0.0f}}, true);

  MotorCmd_Payload_t cmd{};
  bool battery_req = false;
  ASSERT_TRUE(feed_firmware(frame, cmd, battery_req));

  EXPECT_FLOAT_EQ(cmd.thruster_cmds[0], 1.0f);
  EXPECT_FLOAT_EQ(cmd.thruster_cmds[1], -1.0f);
}

TEST_F(FirmwareInterop, BackToBackCommandsAreBothDecoded)
{
  MotorCmd_Payload_t cmd{};
  bool battery_req = false;

  ASSERT_TRUE(feed_firmware(build_motor_cmd({{0.1f, 0, 0, 0}}, true), cmd, battery_req));
  EXPECT_FLOAT_EQ(cmd.thruster_cmds[0], 0.1f);

  ASSERT_TRUE(feed_firmware(build_motor_cmd({{0.9f, 0, 0, 0}}, true), cmd, battery_req));
  EXPECT_FLOAT_EQ(cmd.thruster_cmds[0], 0.9f);
}

// ---------------------------------------------------------------------------
// STM32 -> Pi
// ---------------------------------------------------------------------------

TEST_F(FirmwareInterop, WeDecodeFirmwareTelemetry)
{
  Telemetry_Payload_t telem{};
  telem.esc_erpm[0] = 1234;
  telem.esc_erpm[1] = 5678;
  telem.esc_erpm[2] = 0;
  telem.esc_erpm[3] = 9999;
  telem.is_armed = 1;

  uint8_t buffer[64];
  uint16_t length = 0;
  Comm_BuildTelemetryPacket(&telem, buffer, &length);
  ASSERT_EQ(length, 22u);

  FrameParser parser;
  const auto frames = parser.push(buffer, length);
  ASSERT_EQ(frames.size(), 1u);

  TelemetryPayload decoded{};
  ASSERT_TRUE(frames[0].as_telemetry(decoded));
  EXPECT_EQ(decoded.esc_erpm[0], 1234u);
  EXPECT_EQ(decoded.esc_erpm[1], 5678u);
  EXPECT_EQ(decoded.esc_erpm[3], 9999u);
  EXPECT_EQ(decoded.is_armed, 1u);
}

TEST_F(FirmwareInterop, WeDecodeFirmwareBatteryResponse)
{
  Battery_Payload_t battery{};
  for (int i = 0; i < 6; ++i) {
    battery.cell_voltages[i] = 4.05f * static_cast<float>(i + 1);
  }

  uint8_t buffer[64];
  uint16_t length = 0;
  Comm_BuildBatteryPacket(&battery, buffer, &length);
  ASSERT_EQ(length, 29u);

  FrameParser parser;
  const auto frames = parser.push(buffer, length);
  ASSERT_EQ(frames.size(), 1u);

  BatteryPayload decoded{};
  ASSERT_TRUE(frames[0].as_battery(decoded));
  for (int i = 0; i < 6; ++i) {
    EXPECT_FLOAT_EQ(decoded.cell_voltages[i], 4.05f * static_cast<float>(i + 1));
  }
}

TEST_F(FirmwareInterop, WeReassembleFirmwareFramesArrivingOneByteAtATime)
{
  Telemetry_Payload_t telem{};
  telem.is_armed = 1;
  uint8_t buffer[64];
  uint16_t length = 0;
  Comm_BuildTelemetryPacket(&telem, buffer, &length);

  FrameParser parser;
  for (uint16_t i = 0; i + 1 < length; ++i) {
    EXPECT_TRUE(parser.push(&buffer[i], 1).empty());
  }
  EXPECT_EQ(parser.push(&buffer[length - 1], 1).size(), 1u);
}

// ---------------------------------------------------------------------------
// Struct layout
// ---------------------------------------------------------------------------

TEST_F(FirmwareInterop, StructLayoutsAreIdentical)
{
  EXPECT_EQ(sizeof(MotorCmd_Payload_t), sizeof(mini_rov_hw::stm32::MotorCmdPayload));
  EXPECT_EQ(sizeof(Telemetry_Payload_t), sizeof(mini_rov_hw::stm32::TelemetryPayload));
  EXPECT_EQ(sizeof(Battery_Payload_t), sizeof(mini_rov_hw::stm32::BatteryPayload));

  EXPECT_EQ(offsetof(MotorCmd_Payload_t, arm_cmd), 0u);
  EXPECT_EQ(offsetof(MotorCmd_Payload_t, thruster_cmds), 1u);
  EXPECT_EQ(offsetof(Telemetry_Payload_t, esc_erpm), 0u);
  EXPECT_EQ(offsetof(Telemetry_Payload_t, is_armed), 16u);
}

TEST_F(FirmwareInterop, MessageIdsMatch)
{
  EXPECT_EQ(MSG_ID_TELEMETRY, mini_rov_hw::stm32::kMsgIdTelemetry);
  EXPECT_EQ(MSG_ID_MOTOR_CMD, mini_rov_hw::stm32::kMsgIdMotorCmd);
  EXPECT_EQ(MSG_ID_BATTERY_REQ, mini_rov_hw::stm32::kMsgIdBatteryReq);
  EXPECT_EQ(MSG_ID_BATTERY_RES, mini_rov_hw::stm32::kMsgIdBatteryRes);
  EXPECT_EQ(COMM_HEADER_BYTE1, mini_rov_hw::stm32::kHeaderByte1);
  EXPECT_EQ(COMM_HEADER_BYTE2, mini_rov_hw::stm32::kHeaderByte2);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
