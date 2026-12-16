#!/usr/bin/env python3
# Copyright 2026 Huma AUV
"""
Software stand-in for the STM32F103 Mini ROV thruster controller.

Creates a pseudo-terminal, symlinks it to a well-known path, and speaks the
exact UART protocol from auv_stm @ batarya_telemetry_eklendi_ioc_degisti_minor_fixes
(Core/Src/comm_protocol.c). Point `stm32_bridge`'s `port` parameter at the
symlink and the entire Pi-side stack runs with no hardware attached.

It reproduces the firmware's behaviour that actually matters for testing:

  * the ~3 s ESC arming window at boot during which the main loop does not run
  * a 128-byte RX ring buffer that drops *new* bytes when full
  * the 1 s failsafe that forces every ESC to neutral when frames stop arriving
  * 20 Hz telemetry
  * on-demand battery responses
  * the DShot mapping: neutral 1048, reverse 48..1047, forward 1049..2047

Standalone usage:

    ./stm32_simulator.py --link /tmp/ttyMiniRovStm32 --verbose

Has no ROS dependency, so it can also be driven from a plain Python REPL.
"""

from __future__ import annotations

import argparse
import contextlib
import os
import pty
import struct
import sys
import termios
import time
import tty

HEADER1 = 0xAA
HEADER2 = 0xBB

MSG_ID_TELEMETRY = 0x01
MSG_ID_MOTOR_CMD = 0x10
MSG_ID_BATTERY_REQ = 0x20
MSG_ID_BATTERY_RES = 0x21

HEADER_SIZE = 4
MAX_FRAME_SIZE = 64
RING_BUFFER_SIZE = 128

MOTOR_CMD_STRUCT = struct.Struct('<B4f')   # arm_cmd + 4 thrusters  = 17 bytes
TELEMETRY_STRUCT = struct.Struct('<4IB')   # 4 eRPM + is_armed      = 17 bytes
BATTERY_STRUCT = struct.Struct('<6f')      # 6 cell voltages        = 24 bytes

DSHOT_NEUTRAL = 1048
FAILSAFE_TIMEOUT = 1.0
TELEMETRY_PERIOD = 0.05  # 20 Hz
BOOT_ARMING_TIME = 3.0


def checksum(data: bytes) -> int:
    """Sum of bytes truncated to 8 bits (Comm_CalculateChecksum)."""
    return sum(data) & 0xFF


def build_frame(msg_id: int, payload: bytes) -> bytes:
    frame = bytes([HEADER1, HEADER2, len(payload), msg_id]) + payload
    return frame + bytes([checksum(frame)])


def thrust_to_dshot(value: float) -> int:
    """Mirror the firmware's normalised-command to DShot-throttle mapping."""
    value = max(-1.0, min(1.0, value))
    if value < 0.0:
        return int(DSHOT_NEUTRAL + value * 1000.0)
    return int(DSHOT_NEUTRAL + value * 999.0)


class Stm32Simulator:
    """Protocol state machine plus a pty front end."""

    def __init__(
        self,
        link_path: str | None = None,
        cell_voltages: list[float] | None = None,
        verbose: bool = False,
        boot_arming_time: float = BOOT_ARMING_TIME,
        emulate_ring_buffer: bool = True,
    ) -> None:
        self.verbose = verbose
        self.boot_arming_time = boot_arming_time
        self.emulate_ring_buffer = emulate_ring_buffer

        # Cumulative balance-tap readings for a healthy 6S pack: each tap is
        # measured from pack negative, so they climb.
        self.cell_voltages = cell_voltages or [4.05 * (i + 1) for i in range(6)]

        self._buffer = bytearray()
        self._dropped_bytes = 0

        # Observable state, useful when driving this from a test.
        self.targets = [DSHOT_NEUTRAL] * 4
        self.last_thrust = [0.0, 0.0, 0.0, 0.0]
        self.armed = False
        self.failsafe_active = True
        self.motor_cmd_count = 0
        self.battery_req_count = 0

        self._last_heartbeat: float | None = None
        self._last_telemetry = 0.0
        self._started = time.monotonic()

        self._master_fd, self._slave_fd = pty.openpty()
        tty.setraw(self._slave_fd)
        with contextlib.suppress(termios.error):
            attrs = termios.tcgetattr(self._slave_fd)
            termios.tcsetattr(self._slave_fd, termios.TCSANOW, attrs)
        os.set_blocking(self._master_fd, False)

        self.device_path = os.ttyname(self._slave_fd)
        self.link_path = link_path
        if link_path:
            with contextlib.suppress(FileNotFoundError):
                os.unlink(link_path)
            os.symlink(self.device_path, link_path)

    # -------------------------------------------------------------- #
    # lifecycle

    def close(self) -> None:
        if self.link_path:
            with contextlib.suppress(FileNotFoundError):
                os.unlink(self.link_path)
        for fd in (self._master_fd, self._slave_fd):
            with contextlib.suppress(OSError):
                os.close(fd)

    def __enter__(self) -> 'Stm32Simulator':
        return self

    def __exit__(self, *_exc) -> None:
        self.close()

    @property
    def booting(self) -> bool:
        """Report whether the firmware is still inside its ESC arming loop."""
        return (time.monotonic() - self._started) < self.boot_arming_time

    # -------------------------------------------------------------- #
    # protocol

    def feed(self, data: bytes) -> None:
        """Push received bytes through the firmware's ring-buffer semantics."""
        if self.emulate_ring_buffer:
            # The firmware drops *incoming* bytes once the ring is full rather
            # than overwriting old ones, so a backlog during boot loses the
            # newest commands. Reproducing this keeps the simulator honest.
            space = RING_BUFFER_SIZE - 1 - len(self._buffer)
            if space < len(data):
                self._dropped_bytes += len(data) - max(0, space)
                data = data[:max(0, space)]
        self._buffer.extend(data)

    def parse(self) -> None:
        """Drain complete frames, resynchronising exactly like the firmware."""
        while len(self._buffer) >= HEADER_SIZE + 1:
            if self._buffer[0] != HEADER1 or self._buffer[1] != HEADER2:
                del self._buffer[0]
                continue

            payload_len = self._buffer[2]
            msg_id = self._buffer[3]
            frame_len = HEADER_SIZE + payload_len + 1

            if frame_len > MAX_FRAME_SIZE:
                del self._buffer[0]
                continue
            if len(self._buffer) < frame_len:
                return  # wait for the rest

            frame = bytes(self._buffer[:frame_len])
            if checksum(frame[:-1]) != frame[-1]:
                del self._buffer[0]
                continue

            payload = frame[HEADER_SIZE:HEADER_SIZE + payload_len]
            del self._buffer[:frame_len]
            self._handle(msg_id, payload)

    def _handle(self, msg_id: int, payload: bytes) -> None:
        self._last_heartbeat = time.monotonic()

        if msg_id == MSG_ID_MOTOR_CMD and len(payload) == MOTOR_CMD_STRUCT.size:
            arm_cmd, *thrusters = MOTOR_CMD_STRUCT.unpack(payload)
            self.motor_cmd_count += 1
            self.last_thrust = list(thrusters)
            self.armed = bool(arm_cmd)
            if arm_cmd:
                self.targets = [thrust_to_dshot(value) for value in thrusters]
            else:
                self.targets = [DSHOT_NEUTRAL] * 4
            if self.verbose:
                print(
                    f'[sim] MOTOR arm={arm_cmd} '
                    f"thrust={['%.3f' % t for t in thrusters]} dshot={self.targets}",
                    flush=True,
                )

        elif msg_id == MSG_ID_BATTERY_REQ and len(payload) == 0:
            self.battery_req_count += 1
            self._write(build_frame(
                MSG_ID_BATTERY_RES, BATTERY_STRUCT.pack(*self.cell_voltages)))
            if self.verbose:
                print(f'[sim] BATTERY request #{self.battery_req_count}', flush=True)

        elif self.verbose:
            print(f'[sim] unhandled msg_id=0x{msg_id:02X} len={len(payload)}', flush=True)

    def check_failsafe(self) -> None:
        if self._last_heartbeat is None:
            self.failsafe_active = True
        else:
            self.failsafe_active = (
                time.monotonic() - self._last_heartbeat) > FAILSAFE_TIMEOUT
        if self.failsafe_active and self.targets != [DSHOT_NEUTRAL] * 4:
            if self.verbose:
                print('[sim] FAILSAFE - forcing all ESCs to neutral', flush=True)
            self.targets = [DSHOT_NEUTRAL] * 4
            self.armed = False

    def send_telemetry(self) -> None:
        # The real firmware zero-fills esc_erpm and only sets is_armed; matching
        # that keeps us from writing ROS code against data that is not there yet.
        payload = TELEMETRY_STRUCT.pack(0, 0, 0, 0, 0 if self.failsafe_active else 1)
        self._write(build_frame(MSG_ID_TELEMETRY, payload))

    # -------------------------------------------------------------- #
    # pty plumbing

    def _write(self, data: bytes) -> None:
        with contextlib.suppress(BlockingIOError, OSError):
            os.write(self._master_fd, data)

    def poll(self) -> None:
        """One iteration of the firmware's main loop."""
        try:
            data = os.read(self._master_fd, 4096)
        except BlockingIOError:
            data = b''
        except OSError:
            data = b''

        if data:
            self.feed(data)

        # During the ESC arming loop the firmware never calls the parser, so
        # bytes just pile up in the ring buffer.
        if not self.booting:
            self.parse()
            self.check_failsafe()

            now = time.monotonic()
            if now - self._last_telemetry >= TELEMETRY_PERIOD:
                self._last_telemetry = now
                self.send_telemetry()

    def run(self) -> None:
        print(f'[sim] pty ready at {self.device_path}', flush=True)
        if self.link_path:
            print(f'[sim] symlinked to {self.link_path}', flush=True)
        print(f'[sim] emulating {self.boot_arming_time:.1f}s ESC arming window', flush=True)
        try:
            while True:
                self.poll()
                time.sleep(0.002)
        except KeyboardInterrupt:
            print('\n[sim] shutting down', flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--link', default='/tmp/ttyMiniRovStm32',
        help='symlink path the ROS bridge should open (default: %(default)s)')
    parser.add_argument(
        '--boot-arming-time', type=float, default=BOOT_ARMING_TIME,
        help='seconds to emulate the ESC arming window (0 to skip)')
    parser.add_argument('--verbose', action='store_true', help='log every frame')
    args = parser.parse_args()

    with Stm32Simulator(
        link_path=args.link,
        verbose=args.verbose,
        boot_arming_time=args.boot_arming_time,
    ) as simulator:
        simulator.run()
    return 0


if __name__ == '__main__':
    sys.exit(main())
