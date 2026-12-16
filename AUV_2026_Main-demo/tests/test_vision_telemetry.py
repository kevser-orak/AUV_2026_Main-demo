"""
Tests for the vision <-> flight-controller wire format.

The detector and the ROS node are separate processes, so this format is the
only thing keeping them in agreement. Everything that could arrive from a
misbehaving detector is checked here, because the receiver treats a decode
failure as "no telemetry" and the failsafe depends on that being reliable.
"""
import json
import socket

import pytest

from auv_core import vision_telemetry as vt


def test_roundtrip():
    pkt = vt.decode(vt.encode(7, 'TAKIP', -12.5, valid=True))
    assert pkt['seq'] == 7
    assert pkt['decision'] == 'TAKIP'
    assert pkt['path_angle'] == pytest.approx(-12.5)
    assert pkt['valid'] is True


def test_decision_is_normalised():
    assert vt.decode(vt.encode(1, ' takip ', 0.0))['decision'] == 'TAKIP'
    assert vt.decode(vt.encode(1, 'dur', 0.0))['decision'] == 'DUR'


@pytest.mark.parametrize('bad', [
    b'',
    b'not json at all',
    b'[]',                                   # not an object
    b'{"path_angle": 1.0}',                  # no decision
    b'{"decision": 5, "path_angle": 1.0}',   # decision not a string
    b'{"decision": "TAKIP", "path_angle": "left"}',
    b'{"decision": "TAKIP", "path_angle": NaN}',
    b'{"decision": "TAKIP", "path_angle": Infinity}',
    b'x' * (vt.MAX_DATAGRAM_BYTES + 1),
])
def test_malformed_datagrams_are_rejected(bad):
    with pytest.raises(vt.VisionPacketError):
        vt.decode(bad)


def test_missing_optional_fields_default_safely():
    pkt = vt.decode(b'{"decision":"DUR"}')
    assert pkt['decision'] == 'DUR'
    assert pkt['path_angle'] == 0.0
    assert pkt['valid'] is True
    assert pkt['seq'] == 0


def test_unknown_fields_are_ignored():
    """Lets the detector grow a field without breaking a deployed receiver."""
    raw = json.dumps({'decision': 'TAKIP', 'path_angle': 3.0,
                      'confidence': 0.9, 'blob_area': 1234}).encode()
    pkt = vt.decode(raw)
    assert pkt['decision'] == 'TAKIP'
    assert pkt['path_angle'] == pytest.approx(3.0)


def test_publisher_actually_sends_over_udp():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', 0))
    rx.settimeout(2.0)
    port = rx.getsockname()[1]

    pub = vt.VisionPublisher('127.0.0.1', port)
    try:
        pub.send('TAKIP', -4.25, valid=True)
        pkt = vt.decode(rx.recv(vt.MAX_DATAGRAM_BYTES))
        assert pkt['decision'] == 'TAKIP'
        assert pkt['path_angle'] == pytest.approx(-4.25)
        assert pkt['seq'] == 1
    finally:
        pub.close()
        rx.close()


def test_publisher_survives_a_dead_receiver():
    """The ROS stack not being up yet must never crash the detector."""
    pub = vt.VisionPublisher('127.0.0.1', 1)   # nothing is listening
    try:
        for _ in range(5):
            pub.send('TAKIP', 0.0)
    finally:
        pub.close()
