"""
Vision -> flight-controller telemetry link.

The line detector is a plain Python script, not a ROS node, so it cannot simply
publish a topic. This module is the contract between the two processes and is
imported verbatim by BOTH sides:

    opencv_line_detection/run_vision.py          (sender, no ROS)
    ros2_ws/src/auv_core/auv_core/visual_servo_node.py  (receiver, ROS)

It therefore uses nothing but the standard library.

Transport
    UDP to 127.0.0.1:9100 by default. UDP because a dropped vision frame must
    never block the detector, and because a stalled link has to look like
    silence to the receiver — silence is exactly what trips the failsafe. A
    TCP socket would instead buffer stale frames and deliver them late, which
    is the one behaviour a safety failsafe must never see.

Frame format
    A single JSON object per datagram, one datagram per processed frame:

        {"seq": 41, "t": 1755500000.12, "decision": "TAKIP",
         "path_angle": -7.4, "valid": true}

    decision    "TAKIP" (follow) | "DUR" (end of track, stop) | anything else
                is treated by the receiver as not-following.
    path_angle  degrees, signed. Positive = track centre is to STARBOARD of the
                vehicle's nose, i.e. the vehicle must yaw right to close it.
                This matches the detector's atan2(dx, dy) with dx measured to
                the right in image coordinates.
    valid       false when the detector produced no usable geometry this frame
                (no contour). The angle must be ignored when this is false.

JSON, not a packed struct: this link is two processes on the same box at 20-30
Hz, so the encoding cost is irrelevant, and being able to add a field without
recompiling either side is worth far more than the bytes.
"""

from __future__ import annotations

import json
import socket
import time

DEFAULT_VISION_HOST = '127.0.0.1'
DEFAULT_VISION_PORT = 9100

# A datagram larger than this is not something we produced.
MAX_DATAGRAM_BYTES = 2048

# Decision strings the detector is allowed to emit.
DECISION_FOLLOW = 'TAKIP'
DECISION_STOP = 'DUR'


class VisionPacketError(ValueError):
    """Raised when a datagram cannot be trusted."""


def encode(seq: int, decision: str, path_angle: float,
           valid: bool = True, timestamp: float | None = None) -> bytes:
    """Serialise one frame of vision telemetry."""
    if timestamp is None:
        timestamp = time.time()
    return json.dumps({
        'seq': int(seq),
        't': float(timestamp),
        'decision': str(decision),
        'path_angle': float(path_angle),
        'valid': bool(valid),
    }, separators=(',', ':')).encode('utf-8')


def decode(datagram: bytes) -> dict:
    """
    Parse a datagram into a normalised dict.

    Raises VisionPacketError on anything malformed. The caller should drop the
    packet and carry on: a bad packet is never worth stalling the loop over,
    and if they keep coming the receiver's own staleness watchdog is what stops
    the vehicle -- not an exception here.
    """
    if not datagram or len(datagram) > MAX_DATAGRAM_BYTES:
        raise VisionPacketError(f'implausible datagram of {len(datagram)} B')

    try:
        data = json.loads(datagram.decode('utf-8'))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise VisionPacketError(f'malformed vision JSON: {exc}') from exc

    if not isinstance(data, dict):
        raise VisionPacketError('vision payload is not an object')

    decision = data.get('decision')
    if not isinstance(decision, str):
        raise VisionPacketError('vision payload has no decision string')

    angle = data.get('path_angle', 0.0)
    try:
        angle = float(angle)
    except (TypeError, ValueError) as exc:
        raise VisionPacketError(f'path_angle is not a number: {angle!r}') from exc

    # NaN/inf must not reach a PID controller.
    if angle != angle or angle in (float('inf'), float('-inf')):
        raise VisionPacketError(f'path_angle is not finite: {angle!r}')

    return {
        'seq': int(data.get('seq', 0)),
        't': float(data.get('t', 0.0)),
        'decision': decision.strip().upper(),
        'path_angle': angle,
        'valid': bool(data.get('valid', True)),
    }


class VisionPublisher:
    """Fire-and-forget UDP sender for the detector process."""

    def __init__(self, host: str = DEFAULT_VISION_HOST,
                 port: int = DEFAULT_VISION_PORT):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0

    def send(self, decision: str, path_angle: float, valid: bool = True) -> None:
        self.seq += 1
        try:
            self.sock.sendto(encode(self.seq, decision, path_angle, valid), self.addr)
        except OSError:
            # The receiver being down is a normal condition (the ROS stack may
            # not be up yet). Dropping the frame is the correct response; the
            # receiver's watchdog covers the safety case.
            pass

    def close(self) -> None:
        self.sock.close()
