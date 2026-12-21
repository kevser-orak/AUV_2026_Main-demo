"""
UDP link between the Ground Control Station and the Jetson.

Owns two sockets and one receive thread. Everything the UI needs is behind
plain accessors guarded by a lock, so the Qt thread never blocks on the
network — a dead tether must not freeze the window the pilot is flying from.

The protocol module is imported from the ROS workspace so both ends are
guaranteed to agree; see `auv_gcs/__init__.py` for how it is located. Nothing
here imports rclpy, so this runs on a laptop with no ROS installed.
"""

from __future__ import annotations

import socket
import threading
import time

from auv_gcs import protocol
from auv_gcs.protocol import (
    ControlPacket,
    MsgType,
    ProtocolError,
    SequenceTracker,
    Telemetry,
)


class Link:
    """Bidirectional UDP link to the vehicle."""

    def __init__(
        self,
        jetson_ip: str,
        control_port: int = protocol.DEFAULT_CONTROL_PORT,
        telemetry_port: int = protocol.DEFAULT_TELEMETRY_PORT,
        telemetry_timeout: float = 1.0,
    ):
        self.jetson_ip = jetson_ip
        self.control_port = control_port
        self.telemetry_timeout = telemetry_timeout

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.settimeout(0.5)
        self._rx_sock.bind(('0.0.0.0', telemetry_port))

        self._lock = threading.Lock()
        self._telemetry = Telemetry()
        self._last_telemetry_time = 0.0
        self._downlink_seq = SequenceTracker()
        self._rtt_ms = 0.0

        self._tx_seq = 0
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ tx

    def _next_seq(self) -> int:
        self._tx_seq = (self._tx_seq + 1) & 0xFFFFFFFF
        return self._tx_seq

    def _send(self, msg_type: int, payload: bytes, timestamp: float | None = None) -> bool:
        try:
            datagram = protocol.encode(msg_type, payload, self._next_seq(), timestamp)
            self._tx_sock.sendto(datagram, (self.jetson_ip, self.control_port))
            return True
        except (OSError, ProtocolError):
            # A send failure is normal while the tether is unplugged; the link
            # indicator already tells the pilot. Silently drop.
            return False

    def send_control(self, packet: ControlPacket) -> bool:
        return self._send(MsgType.CONTROL, packet.pack())

    def send_release_minirov(self) -> bool:
        return self._send(MsgType.RELEASE_MINIROV, b'')

    def send_estop(self, latched: bool) -> bool:
        return self._send(MsgType.ESTOP, protocol.pack_flag(latched))

    def send_mode(self, mode: int) -> bool:
        return self._send(MsgType.SET_MODE, protocol.pack_mode(mode))

    def send_ping(self) -> bool:
        return self._send(MsgType.PING, b'', timestamp=time.time())

    def send_mission_start(self, waypoints: dict, coord_mode: str = 'local') -> bool:
        clean_wp = {}
        for name, pt in (waypoints or {}).items():
            clean_wp[name] = [float(pt[0]), float(pt[1])] if pt is not None else None
        payload = protocol.pack_json({
            'coord_mode': coord_mode,
            'waypoints': clean_wp,
        })
        return self._send(MsgType.MISSION_START, payload)

    def send_mission_cancel(self) -> bool:
        return self._send(MsgType.MISSION_CANCEL, b'')

    # ------------------------------------------------------------------ rx

    def _rx_loop(self) -> None:
        while self._running:
            try:
                datagram, _ = self._rx_sock.recvfrom(protocol.MAX_PACKET_BYTES)
            except socket.timeout:
                continue
            except OSError:
                continue

            try:
                msg_type, seq, timestamp, payload = protocol.decode(datagram)
            except ProtocolError:
                continue

            if not self._downlink_seq.accept(seq):
                continue

            if msg_type == MsgType.TELEMETRY:
                try:
                    telemetry = Telemetry.unpack(payload)
                except ProtocolError:
                    continue
                with self._lock:
                    self._telemetry = telemetry
                    self._last_telemetry_time = time.time()

            elif msg_type == MsgType.PONG:
                # The Jetson echoes our send timestamp back untouched, so the
                # round trip needs no clock agreement between the machines.
                with self._lock:
                    self._rtt_ms = max(0.0, (time.time() - timestamp) * 1000.0)

    # -------------------------------------------------------------- getters

    @property
    def telemetry(self) -> Telemetry:
        with self._lock:
            return self._telemetry

    @property
    def connected(self) -> bool:
        with self._lock:
            if self._last_telemetry_time == 0.0:
                return False
            return (time.time() - self._last_telemetry_time) < self.telemetry_timeout

    @property
    def telemetry_age(self) -> float:
        with self._lock:
            if self._last_telemetry_time == 0.0:
                return float('inf')
            return time.time() - self._last_telemetry_time

    @property
    def downlink_loss_pct(self) -> float:
        with self._lock:
            return self._downlink_seq.loss_pct

    @property
    def rtt_ms(self) -> float:
        with self._lock:
            return self._rtt_ms

    # -------------------------------------------------------------- cleanup

    def close(self) -> None:
        self._running = False
        for sock in (self._rx_sock, self._tx_sock):
            try:
                sock.close()
            except OSError:
                pass