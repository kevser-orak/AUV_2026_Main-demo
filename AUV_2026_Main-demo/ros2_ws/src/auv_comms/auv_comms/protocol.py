"""
Wire protocol for the Jetson <-> Ground Station tether link.

This module is the single source of truth for the format, and it is imported
verbatim by BOTH sides. It therefore uses nothing but the standard library —
no rclpy, no numpy — so the ground laptop can run the GCS with only a checkout
of this repository and a Python interpreter.

Framing
    Every datagram is  [ 20-byte header ][ payload ][ 4-byte CRC32 ]

    header := magic(4s) version(B) msg_type(B) seq(I) timestamp(d) length(H)

    The CRC32 covers the header and the payload together, so a truncated or
    corrupted datagram is dropped rather than half-interpreted. UDP already
    checksums, but a 16-bit checksum over a link this noisy is not enough to
    bet a thruster command on.

Channels
    GCS -> Jetson   UDP port 9000   CONTROL at 50 Hz, plus event messages
    Jetson -> GCS   UDP port 9001   TELEMETRY at 20 Hz

Why CONTROL is a packed struct and TELEMETRY is JSON: control is hot-path and
fixed-shape, so it gets a 46-byte struct that never allocates and never varies.
Telemetry is read by a UI that will grow fields all season, so it gets JSON and
can be extended on one side without breaking the other.
"""

from __future__ import annotations

import json
import struct
import time
import zlib
from dataclasses import dataclass, field

MAGIC = b'AUVC'
VERSION = 1

DEFAULT_CONTROL_PORT = 9000     # GCS -> Jetson
DEFAULT_TELEMETRY_PORT = 9001   # Jetson -> GCS

# Largest datagram we will ever build or accept. Telemetry JSON is ~1 kB; this
# leaves room to grow while staying under any sane path MTU after fragmentation.
MAX_PACKET_BYTES = 8192


# --------------------------------------------------------------------------
#  Message types
# --------------------------------------------------------------------------

class MsgType:
    CONTROL = 1          # GCS -> Jetson, 50 Hz pilot input
    TELEMETRY = 2        # Jetson -> GCS, 20 Hz vehicle state
    RELEASE_MINIROV = 3  # GCS -> Jetson, operator pressed release
    ESTOP = 4            # GCS -> Jetson, latch/clear emergency stop
    SET_MODE = 5         # GCS -> Jetson, AUTO / MANUAL
    PING = 6             # GCS -> Jetson, round-trip probe
    PONG = 7             # Jetson -> GCS, reply carrying the ping's timestamp


MODE_AUTO = 0
MODE_MANUAL = 1

MODE_NAMES = {MODE_AUTO: 'AUTO', MODE_MANUAL: 'MANUAL'}
MODE_VALUES = {'AUTO': MODE_AUTO, 'MANUAL': MODE_MANUAL}


# --------------------------------------------------------------------------
#  Button bitmask (CONTROL payload)
# --------------------------------------------------------------------------

class Button:
    ARM = 1 << 0
    DISARM = 1 << 1
    DEADMAN = 1 << 2          # manual authority only while this is held
    BOOST = 1 << 3
    MINIROV_ARM = 1 << 4
    MINIROV_DISARM = 1 << 5
    MINIROV_ESTOP = 1 << 6


# --------------------------------------------------------------------------
#  Header
# --------------------------------------------------------------------------

_HEADER = struct.Struct('<4sBBIdH')
HEADER_SIZE = _HEADER.size          # 20
CRC_SIZE = 4


class ProtocolError(ValueError):
    """Raised when bytes on the wire cannot be trusted."""


def encode(msg_type: int, payload: bytes, seq: int, timestamp: float | None = None) -> bytes:
    """Wrap a payload in the framing and return the datagram."""
    if timestamp is None:
        timestamp = time.time()
    header = _HEADER.pack(
        MAGIC, VERSION, msg_type, seq & 0xFFFFFFFF, timestamp, len(payload))
    body = header + payload
    if len(body) + CRC_SIZE > MAX_PACKET_BYTES:
        raise ProtocolError(
            f'packet of {len(body) + CRC_SIZE} B exceeds the {MAX_PACKET_BYTES} B limit')
    return body + struct.pack('<I', zlib.crc32(body) & 0xFFFFFFFF)


def decode(datagram: bytes) -> tuple[int, int, float, bytes]:
    """
    Validate a datagram and return (msg_type, seq, timestamp, payload).

    Raises ProtocolError on anything that does not verify — the caller should
    simply drop the packet and carry on; a bad packet is never worth stalling
    the loop over.
    """
    if len(datagram) < HEADER_SIZE + CRC_SIZE:
        raise ProtocolError(f'runt packet of {len(datagram)} B')

    body, crc_bytes = datagram[:-CRC_SIZE], datagram[-CRC_SIZE:]
    (expected,) = struct.unpack('<I', crc_bytes)
    if (zlib.crc32(body) & 0xFFFFFFFF) != expected:
        raise ProtocolError('CRC mismatch')

    magic, version, msg_type, seq, timestamp, length = _HEADER.unpack(body[:HEADER_SIZE])
    if magic != MAGIC:
        raise ProtocolError(f'bad magic {magic!r}')
    if version != VERSION:
        raise ProtocolError(f'unsupported protocol version {version}')

    payload = body[HEADER_SIZE:]
    if len(payload) != length:
        raise ProtocolError(
            f'declared payload length {length} but got {len(payload)} B')

    return msg_type, seq, timestamp, payload


# --------------------------------------------------------------------------
#  CONTROL — the hot path
# --------------------------------------------------------------------------

# mode, armed, 4x AUV axes, 4x miniROV axes, button mask
_CONTROL = struct.Struct('<BB4f4fI')
CONTROL_SIZE = _CONTROL.size


@dataclass
class ControlPacket:
    """One frame of pilot intent. Sticks are normalised to [-1, 1]."""

    mode: int = MODE_AUTO
    armed: bool = False

    # Main AUV — 8BitDo joystick
    surge: float = 0.0
    sway: float = 0.0
    heave: float = 0.0
    yaw: float = 0.0

    # Mini ROV — keyboard. Independent fields, so both vehicles can be flown
    # at the same instant by the same packet.
    #
    # rov_sway is RESERVED and always zero. The Mini ROV's four thrusters are
    # two horizontal (surge + yaw) and two vertical (heave + roll) — nothing
    # pushes it sideways, so the Fy row of its allocation matrix is all zeros
    # and any sway demand is silently discarded downstream. The slot is kept so
    # the struct size never changes; reuse it if a lateral or pitch thruster is
    # ever fitted.
    rov_surge: float = 0.0
    rov_sway: float = 0.0
    rov_heave: float = 0.0
    rov_yaw: float = 0.0

    buttons: int = 0

    def pack(self) -> bytes:
        return _CONTROL.pack(
            self.mode & 0xFF,
            1 if self.armed else 0,
            _clamp(self.surge), _clamp(self.sway), _clamp(self.heave), _clamp(self.yaw),
            _clamp(self.rov_surge), _clamp(self.rov_sway),
            _clamp(self.rov_heave), _clamp(self.rov_yaw),
            self.buttons & 0xFFFFFFFF,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> 'ControlPacket':
        if len(payload) != CONTROL_SIZE:
            raise ProtocolError(
                f'CONTROL payload is {len(payload)} B, expected {CONTROL_SIZE}')
        (mode, armed, surge, sway, heave, yaw,
         rov_surge, rov_sway, rov_heave, rov_yaw, buttons) = _CONTROL.unpack(payload)
        # Clamp on receipt too: a corrupt-but-CRC-valid sender must never be
        # able to command more than full stick.
        return cls(
            mode=mode, armed=bool(armed),
            surge=_clamp(surge), sway=_clamp(sway),
            heave=_clamp(heave), yaw=_clamp(yaw),
            rov_surge=_clamp(rov_surge), rov_sway=_clamp(rov_sway),
            rov_heave=_clamp(rov_heave), rov_yaw=_clamp(rov_yaw),
            buttons=buttons,
        )

    def has(self, button: int) -> bool:
        return bool(self.buttons & button)


def _clamp(value: float) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError):
        return 0.0
    if v != v:          # NaN
        return 0.0
    return max(-1.0, min(1.0, v))


# --------------------------------------------------------------------------
#  Event messages — small and self-describing
# --------------------------------------------------------------------------

_FLAG = struct.Struct('<B')


def pack_flag(value: bool) -> bytes:
    return _FLAG.pack(1 if value else 0)


def unpack_flag(payload: bytes) -> bool:
    if len(payload) != _FLAG.size:
        raise ProtocolError(f'flag payload is {len(payload)} B, expected {_FLAG.size}')
    return bool(_FLAG.unpack(payload)[0])


def pack_mode(mode: int) -> bytes:
    return _FLAG.pack(mode & 0xFF)


def unpack_mode(payload: bytes) -> int:
    if len(payload) != _FLAG.size:
        raise ProtocolError(f'mode payload is {len(payload)} B, expected {_FLAG.size}')
    mode = _FLAG.unpack(payload)[0]
    if mode not in MODE_NAMES:
        raise ProtocolError(f'unknown mode {mode}')
    return mode


# --------------------------------------------------------------------------
#  TELEMETRY — extensible on purpose
# --------------------------------------------------------------------------

@dataclass
class Telemetry:
    """
    Vehicle state pushed to the ground at telemetry_rate_hz.

    Add fields freely: the GCS reads by key with a default, so a Jetson running
    newer code never breaks an older GCS and vice versa.
    """

    # Attitude (degrees, so the UI does not have to convert)
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    depth: float = 0.0
    water_temp: float = 0.0

    # Mission / control
    mission_state: str = 'UNKNOWN'
    mode: str = 'AUTO'
    armed: bool = False
    active_source: str = 'AUTO'
    line_command: str = ''

    # Power
    voltage: float = 0.0
    current: float = 0.0

    thrusters: list[float] = field(default_factory=list)

    # Mini ROV
    minirov_online: bool = False
    minirov_armed: bool = False
    minirov_voltage: float = 0.0
    minirov_status: str = ''
    minirov_released: bool = False

    # Link health, filled in by the bridge
    uplink_age: float = 0.0
    uplink_loss_pct: float = 0.0

    def pack(self) -> bytes:
        return json.dumps(self.__dict__, separators=(',', ':')).encode('utf-8')

    @classmethod
    def unpack(cls, payload: bytes) -> 'Telemetry':
        try:
            data = json.loads(payload.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ProtocolError(f'malformed telemetry JSON: {exc}') from exc
        if not isinstance(data, dict):
            raise ProtocolError('telemetry payload is not an object')

        obj = cls()
        for key, value in data.items():
            # Unknown keys are ignored rather than fatal: that is what lets the
            # two sides be deployed independently.
            if hasattr(obj, key):
                setattr(obj, key, value)
        return obj


# --------------------------------------------------------------------------
#  Sequence tracking
# --------------------------------------------------------------------------

class SequenceTracker:
    """
    Rejects stale/duplicate packets and measures loss on one direction.

    UDP reorders. Acting on a control frame that predates one already applied
    would make the vehicle twitch backwards in time, so anything not newer than
    the last accepted sequence is dropped.
    """

    def __init__(self, window: int = 200):
        self.window = window
        self.last_seq: int | None = None
        self.received = 0
        self.lost = 0
        self._span_start: int | None = None

    def accept(self, seq: int) -> bool:
        if self.last_seq is None:
            self.last_seq = seq
            self._span_start = seq
            self.received = 1
            return True

        # Treat a large backwards jump as the peer restarting its counter.
        delta = seq - self.last_seq
        if delta <= 0:
            if delta < -self.window:
                self.reset(seq)
                return True
            return False

        self.lost += delta - 1
        self.last_seq = seq
        self.received += 1

        if self._span_start is not None and (seq - self._span_start) >= self.window:
            self._span_start = seq
            self.received = 1
            self.lost = 0
        return True

    def reset(self, seq: int | None = None) -> None:
        self.last_seq = seq
        self._span_start = seq
        self.received = 1 if seq is not None else 0
        self.lost = 0

    @property
    def loss_pct(self) -> float:
        total = self.received + self.lost
        return 100.0 * self.lost / total if total else 0.0
