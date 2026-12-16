// Copyright 2026 Huma AUV

#include "mini_rov_hw/stm32_protocol.hpp"

#include <algorithm>
#include <cstring>

namespace mini_rov_hw::stm32
{

uint8_t calculate_checksum(const uint8_t * data, std::size_t len)
{
  uint8_t checksum = 0;
  for (std::size_t i = 0; i < len; ++i) {
    checksum = static_cast<uint8_t>(checksum + data[i]);
  }
  return checksum;
}

namespace
{

/// Build a frame around an arbitrary payload and append the trailing checksum.
std::vector<uint8_t> build_frame(uint8_t msg_id, const uint8_t * payload, std::size_t payload_len)
{
  std::vector<uint8_t> frame;
  frame.reserve(kHeaderSize + payload_len + kChecksumSize);
  frame.push_back(kHeaderByte1);
  frame.push_back(kHeaderByte2);
  frame.push_back(static_cast<uint8_t>(payload_len));
  frame.push_back(msg_id);
  frame.insert(frame.end(), payload, payload + payload_len);
  frame.push_back(calculate_checksum(frame.data(), frame.size()));
  return frame;
}

}  // namespace

std::vector<uint8_t> build_motor_cmd(
  const std::array<float, kThrusterCount> & thrust, bool armed)
{
  MotorCmdPayload payload{};
  payload.arm_cmd = armed ? 1U : 0U;
  for (std::size_t i = 0; i < kThrusterCount; ++i) {
    // The firmware clamps too, but clamping here keeps the value we log and the
    // value the ESC sees identical.
    payload.thruster_cmds[i] = std::clamp(thrust[i], -1.0f, 1.0f);
  }

  uint8_t raw[sizeof(MotorCmdPayload)];
  std::memcpy(raw, &payload, sizeof(payload));
  return build_frame(kMsgIdMotorCmd, raw, sizeof(raw));
}

std::vector<uint8_t> build_battery_request()
{
  return build_frame(kMsgIdBatteryReq, nullptr, 0);
}

bool Frame::as_telemetry(TelemetryPayload & out) const
{
  if (msg_id != kMsgIdTelemetry || payload.size() != sizeof(TelemetryPayload)) {
    return false;
  }
  std::memcpy(&out, payload.data(), sizeof(out));
  return true;
}

bool Frame::as_battery(BatteryPayload & out) const
{
  if (msg_id != kMsgIdBatteryRes || payload.size() != sizeof(BatteryPayload)) {
    return false;
  }
  std::memcpy(&out, payload.data(), sizeof(out));
  return true;
}

void FrameParser::reset()
{
  buffer_.clear();
}

std::vector<Frame> FrameParser::push(const uint8_t * data, std::size_t len)
{
  buffer_.insert(buffer_.end(), data, data + len);

  std::vector<Frame> frames;
  std::size_t cursor = 0;

  while (buffer_.size() - cursor >= kMinFrameSize) {
    const uint8_t * p = buffer_.data() + cursor;
    const std::size_t avail = buffer_.size() - cursor;

    if (p[0] != kHeaderByte1 || p[1] != kHeaderByte2) {
      ++cursor;
      ++dropped_bytes_;
      continue;
    }

    const std::size_t payload_len = p[2];
    const uint8_t msg_id = p[3];
    const std::size_t frame_len = kHeaderSize + payload_len + kChecksumSize;

    // Same guard as the firmware: a bogus length must not wedge the parser.
    if (frame_len > kMaxFrameSize) {
      ++cursor;
      ++dropped_bytes_;
      continue;
    }

    if (avail < frame_len) {
      // Valid header but the rest of the frame has not arrived yet. Stop and
      // wait for more bytes rather than discarding a good partial frame.
      break;
    }

    const uint8_t expected = calculate_checksum(p, frame_len - 1);
    if (expected != p[frame_len - 1]) {
      ++cursor;
      ++dropped_bytes_;
      continue;
    }

    Frame frame;
    frame.msg_id = msg_id;
    frame.payload.assign(p + kHeaderSize, p + kHeaderSize + payload_len);
    frames.push_back(std::move(frame));
    cursor += frame_len;
  }

  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(cursor));

  // Safety valve: if the far end is spraying noise that never forms a frame,
  // do not let the buffer grow without bound.
  if (buffer_.size() > 4 * kMaxFrameSize) {
    const std::size_t excess = buffer_.size() - kMaxFrameSize;
    dropped_bytes_ += excess;
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(excess));
  }

  return frames;
}

}  // namespace mini_rov_hw::stm32
