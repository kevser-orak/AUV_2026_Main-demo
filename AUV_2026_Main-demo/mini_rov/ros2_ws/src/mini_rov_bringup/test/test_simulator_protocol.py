# Copyright 2026 Huma AUV
"""
Tests for the STM32F103 simulator itself.

The simulator is the reference the rest of the test environment trusts, so it
gets checked against the firmware's documented behaviour independently, without
ROS in the loop.
"""

import os
import struct
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))

from stm32_simulator import (  # noqa: E402
    BATTERY_STRUCT,
    build_frame,
    checksum,
    DSHOT_NEUTRAL,
    MOTOR_CMD_STRUCT,
    MSG_ID_BATTERY_REQ,
    MSG_ID_BATTERY_RES,
    MSG_ID_MOTOR_CMD,
    MSG_ID_TELEMETRY,
    Stm32Simulator,
    TELEMETRY_STRUCT,
    thrust_to_dshot,
)


@pytest.fixture
def sim():
    simulator = Stm32Simulator(link_path=None, boot_arming_time=0.0)
    yield simulator
    simulator.close()


def motor_frame(thrust, armed=True):
    return build_frame(
        MSG_ID_MOTOR_CMD, MOTOR_CMD_STRUCT.pack(1 if armed else 0, *thrust))


def test_struct_sizes_match_the_firmware():
    assert MOTOR_CMD_STRUCT.size == 17
    assert TELEMETRY_STRUCT.size == 17
    assert BATTERY_STRUCT.size == 24


def test_checksum_is_a_truncated_byte_sum():
    assert checksum(bytes([0xAA, 0xBB, 0x11, 0x10, 0x01])) == 0x87
    assert checksum(bytes([0xFF] * 300)) == 212


def test_build_frame_layout():
    frame = build_frame(MSG_ID_TELEMETRY, b'\x01\x02')
    assert frame[:4] == bytes([0xAA, 0xBB, 2, MSG_ID_TELEMETRY])
    assert frame[-1] == checksum(frame[:-1])


@pytest.mark.parametrize(
    'value,expected',
    [
        (0.0, DSHOT_NEUTRAL),
        (1.0, DSHOT_NEUTRAL + 999),
        (-1.0, DSHOT_NEUTRAL - 1000),
        (0.5, DSHOT_NEUTRAL + 499),
        (2.0, DSHOT_NEUTRAL + 999),   # clamped
        (-2.0, DSHOT_NEUTRAL - 1000),  # clamped
    ],
)
def test_dshot_mapping_matches_the_firmware(value, expected):
    assert thrust_to_dshot(value) == expected


def test_dshot_range_stays_inside_the_protocol_window():
    # DShot throttle values live in 48..2047; below 48 are special commands.
    for value in (-1.0, -0.5, 0.0, 0.5, 1.0):
        assert 48 <= thrust_to_dshot(value) <= 2047


def test_motor_command_is_decoded(sim):
    sim.feed(motor_frame([0.25, -0.25, 0.5, -0.5]))
    sim.parse()

    assert sim.motor_cmd_count == 1
    assert sim.armed is True
    assert sim.last_thrust == pytest.approx([0.25, -0.25, 0.5, -0.5], abs=1e-6)
    assert sim.targets == [thrust_to_dshot(v) for v in (0.25, -0.25, 0.5, -0.5)]


def test_disarmed_command_forces_neutral(sim):
    sim.feed(motor_frame([1.0, 1.0, 1.0, 1.0], armed=False))
    sim.parse()
    assert sim.targets == [DSHOT_NEUTRAL] * 4


def test_frame_split_across_feeds_is_reassembled(sim):
    frame = motor_frame([0.1, 0.2, 0.3, 0.4])
    for byte in frame[:-1]:
        sim.feed(bytes([byte]))
        sim.parse()
        assert sim.motor_cmd_count == 0
    sim.feed(frame[-1:])
    sim.parse()
    assert sim.motor_cmd_count == 1


def test_corrupt_checksum_is_rejected(sim):
    frame = bytearray(motor_frame([0.5] * 4))
    frame[-1] ^= 0xFF
    sim.feed(bytes(frame))
    sim.parse()
    assert sim.motor_cmd_count == 0


def test_parser_resynchronises_after_noise(sim):
    sim.feed(b'\x00\xFF\xAA\x12' + motor_frame([0.1, 0.1, 0.1, 0.1]))
    sim.parse()
    assert sim.motor_cmd_count == 1


def test_oversized_length_does_not_stall_the_parser(sim):
    sim.feed(bytes([0xAA, 0xBB, 200, MSG_ID_MOTOR_CMD, 0x00]))
    sim.feed(motor_frame([0.2] * 4))
    sim.parse()
    assert sim.motor_cmd_count == 1


def test_battery_request_is_answered(sim):
    sim.feed(build_frame(MSG_ID_BATTERY_REQ, b''))
    sim.parse()

    assert sim.battery_req_count == 1
    reply = os.read(sim._slave_fd, 256)
    assert reply[3] == MSG_ID_BATTERY_RES
    voltages = BATTERY_STRUCT.unpack(reply[4:4 + BATTERY_STRUCT.size])
    assert voltages == pytest.approx(sim.cell_voltages, abs=1e-4)


def test_battery_voltages_are_cumulative_and_rising(sim):
    # Balance taps read from pack negative, so each is higher than the last.
    assert all(
        sim.cell_voltages[i] < sim.cell_voltages[i + 1]
        for i in range(len(sim.cell_voltages) - 1))


def test_failsafe_engages_after_one_second_of_silence(sim):
    sim.feed(motor_frame([0.8] * 4))
    sim.parse()
    sim.check_failsafe()
    assert sim.failsafe_active is False
    assert sim.targets != [DSHOT_NEUTRAL] * 4

    # Backdate the heartbeat instead of sleeping for a real second.
    sim._last_heartbeat = time.monotonic() - 1.5
    sim.check_failsafe()

    assert sim.failsafe_active is True
    assert sim.targets == [DSHOT_NEUTRAL] * 4
    assert sim.armed is False


def test_failsafe_is_active_before_any_command(sim):
    sim.check_failsafe()
    assert sim.failsafe_active is True


def test_telemetry_reports_arm_state_and_zero_erpm(sim):
    sim.feed(motor_frame([0.3] * 4))
    sim.parse()
    sim.check_failsafe()
    sim.send_telemetry()

    frame = os.read(sim._slave_fd, 256)
    assert frame[3] == MSG_ID_TELEMETRY
    *erpm, armed = TELEMETRY_STRUCT.unpack(frame[4:4 + TELEMETRY_STRUCT.size])
    # The real firmware zero-fills eRPM today; the simulator must not invent it.
    assert erpm == [0, 0, 0, 0]
    assert armed == 1


def test_ring_buffer_drops_new_bytes_when_full():
    simulator = Stm32Simulator(link_path=None, boot_arming_time=0.0)
    try:
        # Ten 22-byte frames is 220 bytes into a 128-byte ring.
        for _ in range(10):
            simulator.feed(motor_frame([0.1] * 4))
        assert simulator._dropped_bytes > 0
        assert len(simulator._buffer) < 128
    finally:
        simulator.close()


def test_boot_window_defers_parsing():
    simulator = Stm32Simulator(link_path=None, boot_arming_time=5.0)
    try:
        assert simulator.booting is True
        os.write(simulator._slave_fd, motor_frame([0.5] * 4))
        time.sleep(0.05)
        simulator.poll()
        # During the emulated ESC arming window the firmware never parses.
        assert simulator.motor_cmd_count == 0
    finally:
        simulator.close()


def test_pty_round_trip_through_the_device_node():
    simulator = Stm32Simulator(link_path=None, boot_arming_time=0.0)
    try:
        fd = os.open(simulator.device_path, os.O_RDWR | os.O_NOCTTY)
        try:
            os.write(fd, motor_frame([0.6, -0.6, 0.2, -0.2]))
            deadline = time.monotonic() + 2.0
            while simulator.motor_cmd_count == 0 and time.monotonic() < deadline:
                simulator.poll()
                time.sleep(0.005)
            assert simulator.motor_cmd_count == 1
            assert simulator.last_thrust == pytest.approx(
                [0.6, -0.6, 0.2, -0.2], abs=1e-6)
        finally:
            os.close(fd)
    finally:
        simulator.close()


def test_symlink_is_created_and_removed(tmp_path):
    link = str(tmp_path / 'ttyTest')
    simulator = Stm32Simulator(link_path=link, boot_arming_time=0.0)
    try:
        assert os.path.islink(link)
        assert os.path.realpath(link) == os.path.realpath(simulator.device_path)
    finally:
        simulator.close()
    assert not os.path.exists(link)


def test_motor_payload_is_little_endian():
    frame = motor_frame([1.0, 0.0, 0.0, 0.0])
    # arm byte at index 4, then the first float little-endian.
    assert frame[4] == 1
    assert struct.unpack('<f', frame[5:9])[0] == pytest.approx(1.0)
