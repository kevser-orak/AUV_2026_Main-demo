// Copyright 2026 Huma AUV
//
// These tests pin the wire format against the STM32F103 firmware. If one of
// them fails after a firmware change, the two sides have diverged and the ROV
// would misinterpret every frame - fix the mismatch, do not relax the test.

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

#include "mini_rov_hw/stm32_protocol.hpp"

using mini_rov_hw::stm32::BatteryPayload;
using mini_rov_hw::stm32::FrameParser;
using mini_rov_hw::stm32::MotorCmdPayload;
using mini_rov_hw::stm32::TelemetryPayload;
using mini_rov_hw::stm32::build_battery_request;
using mini_rov_hw::stm32::build_motor_cmd;
using mini_rov_hw::stm32::calculate_checksum;
using mini_rov_hw::stm32::kMaxFrameSize;

TEST(Checksum, MatchesFirmwareSumOfBytes)
{
  const uint8_t data[] = {0xAA, 0xBB, 0x11, 0x10, 0x01};
  // 170 + 187 + 17 + 16 + 1 = 391 -> truncated to 8 bits = 135 = 0x87
  EXPECT_EQ(calculate_checksum(data, sizeof(data)), 0x87);
}

TEST(Checksum, WrapsAtEightBits)
{
  const std::vector<uint8_t> data(300, 0xFF);
  // 300 * 255 = 76500; 76500 mod 256 = 212
  EXPECT_EQ(calculate_checksum(data.data(), data.size()), 212);
}

TEST(MotorCmd, HasExactFirmwareLayout)
{
  const auto frame = build_motor_cmd({{0.5f, -0.5f, 1.0f, 0.0f}}, true);

  // Header(4) + payload(17) + checksum(1)
  ASSERT_EQ(frame.size(), 22u);
  EXPECT_EQ(frame[0], 0xAA);
  EXPECT_EQ(frame[1], 0xBB);
  EXPECT_EQ(frame[2], 17u);   // sizeof(MotorCmd_Payload_t)
  EXPECT_EQ(frame[3], 0x10);  // MSG_ID_MOTOR_CMD
  EXPECT_EQ(frame[4], 1u);    // arm_cmd

  // Firmware does: memcpy(thruster_cmds, &buf[5], sizeof(float) * 4)
  float decoded[4];
  std::memcpy(decoded, frame.data() + 5, sizeof(decoded));
  EXPECT_FLOAT_EQ(decoded[0], 0.5f);
  EXPECT_FLOAT_EQ(decoded[1], -0.5f);
  EXPECT_FLOAT_EQ(decoded[2], 1.0f);
  EXPECT_FLOAT_EQ(decoded[3], 0.0f);

  EXPECT_EQ(frame.back(), calculate_checksum(frame.data(), frame.size() - 1));
}

TEST(MotorCmd, ClampsOutOfRangeThrust)
{
  const auto frame = build_motor_cmd({{5.0f, -5.0f, 0.0f, 0.0f}}, false);
  float decoded[4];
  std::memcpy(decoded, frame.data() + 5, sizeof(decoded));
  EXPECT_FLOAT_EQ(decoded[0], 1.0f);
  EXPECT_FLOAT_EQ(decoded[1], -1.0f);
  EXPECT_EQ(frame[4], 0u);  // disarmed
}

TEST(BatteryRequest, IsFiveBytesWithEmptyPayload)
{
  const auto frame = build_battery_request();
  ASSERT_EQ(frame.size(), 5u);
  EXPECT_EQ(frame[0], 0xAA);
  EXPECT_EQ(frame[1], 0xBB);
  EXPECT_EQ(frame[2], 0u);
  EXPECT_EQ(frame[3], 0x20);  // MSG_ID_BATTERY_REQ
  EXPECT_EQ(frame[4], calculate_checksum(frame.data(), 4));
}

namespace
{

/// Build an inbound frame the way the firmware's Comm_Build*Packet() does.
std::vector<uint8_t> make_frame(uint8_t msg_id, const std::vector<uint8_t> & payload)
{
  std::vector<uint8_t> frame{0xAA, 0xBB, static_cast<uint8_t>(payload.size()), msg_id};
  frame.insert(frame.end(), payload.begin(), payload.end());
  frame.push_back(calculate_checksum(frame.data(), frame.size()));
  return frame;
}

std::vector<uint8_t> telemetry_payload(const uint32_t erpm[4], uint8_t armed)
{
  TelemetryPayload payload{};
  for (int i = 0; i < 4; ++i) {
    payload.esc_erpm[i] = erpm[i];
  }
  payload.is_armed = armed;
  std::vector<uint8_t> bytes(sizeof(payload));
  std::memcpy(bytes.data(), &payload, sizeof(payload));
  return bytes;
}

}  // namespace

TEST(FrameParser, DecodesTelemetryFrame)
{
  const uint32_t erpm[4] = {1000, 2000, 3000, 4000};
  const auto frame = make_frame(0x01, telemetry_payload(erpm, 1));

  FrameParser parser;
  const auto frames = parser.push(frame.data(), frame.size());

  ASSERT_EQ(frames.size(), 1u);
  TelemetryPayload decoded{};
  ASSERT_TRUE(frames[0].as_telemetry(decoded));
  EXPECT_EQ(decoded.esc_erpm[0], 1000u);
  EXPECT_EQ(decoded.esc_erpm[3], 4000u);
  EXPECT_EQ(decoded.is_armed, 1u);
}

TEST(FrameParser, DecodesBatteryResponse)
{
  BatteryPayload payload{};
  for (int i = 0; i < 6; ++i) {
    payload.cell_voltages[i] = 4.0f * static_cast<float>(i + 1);
  }
  std::vector<uint8_t> bytes(sizeof(payload));
  std::memcpy(bytes.data(), &payload, sizeof(payload));
  const auto frame = make_frame(0x21, bytes);

  FrameParser parser;
  const auto frames = parser.push(frame.data(), frame.size());

  ASSERT_EQ(frames.size(), 1u);
  BatteryPayload decoded{};
  ASSERT_TRUE(frames[0].as_battery(decoded));
  EXPECT_FLOAT_EQ(decoded.cell_voltages[0], 4.0f);
  EXPECT_FLOAT_EQ(decoded.cell_voltages[5], 24.0f);
}

TEST(FrameParser, ReassemblesFrameSplitAcrossReads)
{
  const uint32_t erpm[4] = {7, 8, 9, 10};
  const auto frame = make_frame(0x01, telemetry_payload(erpm, 0));

  FrameParser parser;
  // Feed one byte at a time - the worst case a slow UART can produce.
  for (std::size_t i = 0; i + 1 < frame.size(); ++i) {
    EXPECT_TRUE(parser.push(&frame[i], 1).empty()) << "premature frame at byte " << i;
  }
  const auto frames = parser.push(&frame.back(), 1);
  ASSERT_EQ(frames.size(), 1u);

  TelemetryPayload decoded{};
  ASSERT_TRUE(frames[0].as_telemetry(decoded));
  EXPECT_EQ(decoded.esc_erpm[0], 7u);
}

TEST(FrameParser, ResynchronisesAfterLeadingGarbage)
{
  const uint32_t erpm[4] = {1, 2, 3, 4};
  const auto good = make_frame(0x01, telemetry_payload(erpm, 1));

  std::vector<uint8_t> stream{0x00, 0xFF, 0xAA, 0x12, 0xAA};  // noise, incl. a false header
  stream.insert(stream.end(), good.begin(), good.end());

  FrameParser parser;
  const auto frames = parser.push(stream.data(), stream.size());

  ASSERT_EQ(frames.size(), 1u);
  EXPECT_GT(parser.dropped_bytes(), 0u);
}

TEST(FrameParser, RejectsCorruptedChecksum)
{
  const uint32_t erpm[4] = {1, 2, 3, 4};
  auto frame = make_frame(0x01, telemetry_payload(erpm, 1));
  frame.back() ^= 0xFF;

  FrameParser parser;
  EXPECT_TRUE(parser.push(frame.data(), frame.size()).empty());
}

TEST(FrameParser, DecodesBackToBackFrames)
{
  const uint32_t erpm_a[4] = {1, 1, 1, 1};
  const uint32_t erpm_b[4] = {2, 2, 2, 2};
  auto stream = make_frame(0x01, telemetry_payload(erpm_a, 1));
  const auto second = make_frame(0x01, telemetry_payload(erpm_b, 0));
  stream.insert(stream.end(), second.begin(), second.end());

  FrameParser parser;
  const auto frames = parser.push(stream.data(), stream.size());
  ASSERT_EQ(frames.size(), 2u);

  TelemetryPayload first{}, last{};
  ASSERT_TRUE(frames[0].as_telemetry(first));
  ASSERT_TRUE(frames[1].as_telemetry(last));
  EXPECT_EQ(first.esc_erpm[0], 1u);
  EXPECT_EQ(last.esc_erpm[0], 2u);
}

TEST(FrameParser, DiscardsOversizedLengthWithoutStalling)
{
  // A noise byte claiming payload_len = 200 must not wedge the parser; the
  // firmware guards this the same way (expected_packet_len > 64 -> pop one).
  std::vector<uint8_t> stream{0xAA, 0xBB, 200, 0x01, 0x00};
  const uint32_t erpm[4] = {5, 5, 5, 5};
  const auto good = make_frame(0x01, telemetry_payload(erpm, 1));
  stream.insert(stream.end(), good.begin(), good.end());

  FrameParser parser;
  const auto frames = parser.push(stream.data(), stream.size());
  ASSERT_EQ(frames.size(), 1u);
}

TEST(FrameParser, DoesNotGrowUnboundedOnPureNoise)
{
  FrameParser parser;
  const std::vector<uint8_t> noise(1024, 0xAA);
  parser.push(noise.data(), noise.size());
  EXPECT_LE(parser.buffered(), 4 * kMaxFrameSize);
}

TEST(PayloadSizes, MatchFirmwareStructs)
{
  EXPECT_EQ(sizeof(MotorCmdPayload), 17u);
  EXPECT_EQ(sizeof(TelemetryPayload), 17u);
  EXPECT_EQ(sizeof(BatteryPayload), 24u);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
