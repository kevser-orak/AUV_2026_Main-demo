#!/usr/bin/env python3
"""
Jetson-side bridge between the ROS graph and the Ground Control Station.

    downlink   ROS topics ──▶ TELEMETRY datagrams ──▶ GCS (UDP 9001)
    uplink     GCS (UDP 9000) ──▶ CONTROL/events ──▶ /control/*, /mini_rov/*

The socket work runs on daemon threads so a blocked or dead ground station can
never stall the ROS executor. The uplink thread only parks the newest decoded
packet in a slot; a ROS timer consumes it and does all the publishing, which
keeps every ROS call on the executor's thread.

Failsafe: if no CONTROL packet arrives within `gcs_timeout_sec` the bridge
zeroes the manual wrench and the miniROV command, and (when configured) forces
the vehicle back to a safe mode. The mission's own line-loss failsafe then
takes it from there.
"""

from __future__ import annotations

import math
import socket
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Wrench
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64MultiArray, String
from std_srvs.srv import SetBool

from auv_comms import protocol
from auv_comms.protocol import (
    Button,
    ControlPacket,
    MODE_NAMES,
    MsgType,
    ProtocolError,
    SequenceTracker,
    Telemetry,
)

# The mini ROV messages live in a separate workspace that may not be built on
# every machine. Its status is a nice-to-have on the telemetry panel, so we
# degrade gracefully instead of refusing to start.
try:
    from mini_rov_msgs.msg import RovStatus
except ImportError:  # pragma: no cover - depends on the workspace layout
    RovStatus = None


class CommsBridgeNode(Node):

    def __init__(self):
        super().__init__('comms_bridge')

        # ------ Parameters ------
        self.declare_parameter('gcs_ip', '192.168.1.50')
        self.declare_parameter('control_port', protocol.DEFAULT_CONTROL_PORT)
        self.declare_parameter('telemetry_port', protocol.DEFAULT_TELEMETRY_PORT)
        self.declare_parameter('bind_address', '0.0.0.0')

        self.declare_parameter('telemetry_rate_hz', 20.0)
        self.declare_parameter('uplink_rate_hz', 50.0)
        self.declare_parameter('gcs_timeout_sec', 0.5)
        self.declare_parameter('failsafe_mode', 'AUTO')

        # Stick (-1..1) -> body wrench for manual AUV control.
        self.declare_parameter('max_manual_surge', 25.0)
        self.declare_parameter('max_manual_sway', 25.0)
        self.declare_parameter('max_manual_heave', 25.0)
        self.declare_parameter('max_manual_yaw_torque', 8.0)
        self.declare_parameter('boost_gain', 1.5)
        self.declare_parameter('require_deadman', True)

        # Mini ROV pilot scaling. The Pi's supervisor clamps to +/-1 anyway.
        self.declare_parameter('minirov_linear_gain', 1.0)
        self.declare_parameter('minirov_angular_gain', 1.0)

        self._gcs_ip = str(self.get_parameter('gcs_ip').value)
        self._telemetry_port = int(self.get_parameter('telemetry_port').value)
        control_port = int(self.get_parameter('control_port').value)
        bind_address = str(self.get_parameter('bind_address').value)

        # ------ Telemetry cache ------
        self._tlm = Telemetry()
        self._tlm_lock = threading.Lock()
        self._minirov_seen = False

        # ------ Uplink state ------
        self._pending_control: ControlPacket | None = None
        self._pending_lock = threading.Lock()
        self._last_control_time = self.get_clock().now()
        self._link_up = False
        self._uplink_seq = SequenceTracker()
        self._tx_seq = 0
        self._estop_latched = False

        # ------ Publishers (uplink destinations) ------
        self.manual_wrench_pub = self.create_publisher(Wrench, '/control/wrench_manual', 10)
        self.mode_pub = self.create_publisher(String, '/control/mode', 10)
        self.estop_pub = self.create_publisher(Bool, '/control/estop', 10)
        self.manual_arm_pub = self.create_publisher(Bool, '/control/arm_manual', 10)

        self.rov_cmd_pub = self.create_publisher(Twist, '/mini_rov/cmd_vel', 10)
        self.rov_arm_pub = self.create_publisher(Bool, '/mini_rov/arm', 10)
        self.rov_estop_pub = self.create_publisher(Bool, '/mini_rov/estop', 10)

        # ------ Subscribers (downlink sources) ------
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Float32, '/sensor/depth', self._depth_cb, 10)
        self.create_subscription(Float32, '/sensor/water_temp', self._temp_cb, 10)
        self.create_subscription(Float32, '/sensor/esc_voltage', self._voltage_cb, 10)
        self.create_subscription(Float32, '/sensor/esc_current', self._current_cb, 10)
        self.create_subscription(
            Float64MultiArray, '/control/thrusters', self._thrusters_cb, 10)
        self.create_subscription(String, '/mission/state', self._mission_state_cb, 10)
        self.create_subscription(String, '/control/mode', self._mode_echo_cb, 10)
        self.create_subscription(Bool, '/control/arm', self._arm_echo_cb, 10)
        self.create_subscription(String, '/control/active_source', self._source_cb, 10)
        self.create_subscription(
            String, '/perception/line_command', self._line_cb, 10)
        self.create_subscription(Bool, '/control/solenoid', self._solenoid_cb, 10)
        self.create_subscription(BatteryState, '/mini_rov/battery', self._rov_battery_cb, 10)
        if RovStatus is not None:
            self.create_subscription(RovStatus, '/mini_rov/status', self._rov_status_cb, 10)
        else:
            self.get_logger().warn(
                'mini_rov_msgs is not on this machine — miniROV status will not be '
                'reported to the GCS. Build mini_rov_msgs on the Jetson to enable it.')

        # ------ MiniROV release service client ------
        self.release_client = self.create_client(SetBool, '/auv/release_minirov')

        # ------ Sockets ------
        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.settimeout(0.5)
        self._rx_sock.bind((bind_address, control_port))

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

        # ------ Timers ------
        self.create_timer(
            1.0 / max(1.0, float(self.get_parameter('telemetry_rate_hz').value)),
            self._send_telemetry)
        self.create_timer(
            1.0 / max(1.0, float(self.get_parameter('uplink_rate_hz').value)),
            self._apply_uplink)

        self.get_logger().info(
            f'Comms bridge up. Listening on {bind_address}:{control_port}, '
            f'telemetry to {self._gcs_ip}:{self._telemetry_port}.')

    # ==================================================================== #
    #  Downlink — cache ROS state, push it at a fixed rate
    # ==================================================================== #

    def _odom_cb(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        with self._tlm_lock:
            self._tlm.roll = math.degrees(roll)
            self._tlm.pitch = math.degrees(pitch)
            self._tlm.yaw = math.degrees(yaw)

    def _depth_cb(self, msg: Float32) -> None:
        with self._tlm_lock:
            self._tlm.depth = float(msg.data)

    def _temp_cb(self, msg: Float32) -> None:
        with self._tlm_lock:
            self._tlm.water_temp = float(msg.data)

    def _voltage_cb(self, msg: Float32) -> None:
        with self._tlm_lock:
            self._tlm.voltage = float(msg.data)

    def _current_cb(self, msg: Float32) -> None:
        with self._tlm_lock:
            self._tlm.current = float(msg.data)

    def _thrusters_cb(self, msg: Float64MultiArray) -> None:
        with self._tlm_lock:
            self._tlm.thrusters = [round(float(v), 3) for v in msg.data]

    def _mission_state_cb(self, msg: String) -> None:
        with self._tlm_lock:
            self._tlm.mission_state = msg.data

    def _mode_echo_cb(self, msg: String) -> None:
        with self._tlm_lock:
            self._tlm.mode = msg.data

    def _arm_echo_cb(self, msg: Bool) -> None:
        with self._tlm_lock:
            self._tlm.armed = bool(msg.data)

    def _source_cb(self, msg: String) -> None:
        with self._tlm_lock:
            self._tlm.active_source = msg.data

    def _line_cb(self, msg: String) -> None:
        with self._tlm_lock:
            self._tlm.line_command = msg.data

    def _solenoid_cb(self, msg: Bool) -> None:
        if msg.data:
            with self._tlm_lock:
                self._tlm.minirov_released = True

    def _rov_battery_cb(self, msg: BatteryState) -> None:
        with self._tlm_lock:
            self._tlm.minirov_voltage = float(msg.voltage)
            self._tlm.minirov_online = True

    def _rov_status_cb(self, msg) -> None:
        with self._tlm_lock:
            self._tlm.minirov_online = True
            self._tlm.minirov_armed = bool(msg.armed)
            self._tlm.minirov_status = (
                f'failsafe={msg.failsafe} pilot={"ok" if msg.pilot_link_ok else "LOST"} '
                f'stm32={"ok" if msg.stm32_link_ok else "LOST"}'
            )

    def _send_telemetry(self) -> None:
        with self._tlm_lock:
            self._tlm.uplink_age = round(self._uplink_age(), 3)
            self._tlm.uplink_loss_pct = round(self._uplink_seq.loss_pct, 1)
            payload = self._tlm.pack()

        try:
            datagram = protocol.encode(MsgType.TELEMETRY, payload, self._next_seq())
            self._tx_sock.sendto(datagram, (self._gcs_ip, self._telemetry_port))
        except (OSError, ProtocolError) as exc:
            self.get_logger().warn(
                f'Telemetry send failed: {exc}', throttle_duration_sec=5.0)

    def _next_seq(self) -> int:
        self._tx_seq = (self._tx_seq + 1) & 0xFFFFFFFF
        return self._tx_seq

    # ==================================================================== #
    #  Uplink — receive on a thread, publish on the executor
    # ==================================================================== #

    def _rx_loop(self) -> None:
        while self._running:
            try:
                datagram, addr = self._rx_sock.recvfrom(protocol.MAX_PACKET_BYTES)
            except socket.timeout:
                continue
            except OSError:
                if self._running:
                    self.get_logger().warn('Uplink socket error', throttle_duration_sec=5.0)
                continue

            try:
                msg_type, seq, timestamp, payload = protocol.decode(datagram)
            except ProtocolError as exc:
                self.get_logger().warn(
                    f'Dropped bad packet from {addr[0]}: {exc}',
                    throttle_duration_sec=5.0)
                continue

            if not self._uplink_seq.accept(seq):
                continue    # stale or duplicate — a reordered UDP frame

            self._handle_packet(msg_type, payload, addr, timestamp)

    def _handle_packet(self, msg_type: int, payload: bytes, addr, timestamp: float) -> None:
        if msg_type == MsgType.CONTROL:
            try:
                packet = ControlPacket.unpack(payload)
            except ProtocolError as exc:
                self.get_logger().warn(f'Bad CONTROL packet: {exc}',
                                       throttle_duration_sec=5.0)
                return
            with self._pending_lock:
                self._pending_control = packet
            self._last_control_time = self.get_clock().now()
            if not self._link_up:
                self._link_up = True
                self.get_logger().info(f'Ground station link established ({addr[0]}).')

        elif msg_type == MsgType.RELEASE_MINIROV:
            self._request_release()

        elif msg_type == MsgType.ESTOP:
            try:
                latched = protocol.unpack_flag(payload)
            except ProtocolError:
                return
            self._estop_latched = latched
            self.estop_pub.publish(Bool(data=latched))
            self.rov_estop_pub.publish(Bool(data=latched))
            self.get_logger().error(
                'EMERGENCY STOP from GCS' if latched else 'Emergency stop cleared by GCS')

        elif msg_type == MsgType.SET_MODE:
            try:
                mode = protocol.unpack_mode(payload)
            except ProtocolError:
                return
            self.mode_pub.publish(String(data=MODE_NAMES[mode]))
            self.get_logger().warn(f'Mode change from GCS → {MODE_NAMES[mode]}')

        elif msg_type == MsgType.PING:
            try:
                reply = protocol.encode(
                    MsgType.PONG, payload, self._next_seq(), timestamp)
                self._tx_sock.sendto(reply, (self._gcs_ip, self._telemetry_port))
            except (OSError, ProtocolError):
                pass

    def _uplink_age(self) -> float:
        return (self.get_clock().now() - self._last_control_time).nanoseconds / 1e9

    def _apply_uplink(self) -> None:
        """Publish the newest pilot input, or the failsafe if the link is dead."""
        if self._uplink_age() > float(self.get_parameter('gcs_timeout_sec').value):
            self._apply_link_failsafe()
            return

        with self._pending_lock:
            packet = self._pending_control

        if packet is None:
            return

        # ---- Main AUV ----
        gain = 1.0
        if packet.has(Button.BOOST):
            gain = float(self.get_parameter('boost_gain').value)

        # The dead-man is what makes "seize control instantly" safe: releasing
        # the shoulder button drops manual authority to zero without needing a
        # mode change round-trip.
        live = packet.has(Button.DEADMAN) or not bool(
            self.get_parameter('require_deadman').value)

        wrench = Wrench()
        if live:
            wrench.force.x = packet.surge * float(
                self.get_parameter('max_manual_surge').value) * gain
            wrench.force.y = packet.sway * float(
                self.get_parameter('max_manual_sway').value) * gain
            wrench.force.z = packet.heave * float(
                self.get_parameter('max_manual_heave').value) * gain
            wrench.torque.z = packet.yaw * float(
                self.get_parameter('max_manual_yaw_torque').value) * gain
        self.manual_wrench_pub.publish(wrench)

        if packet.has(Button.ARM):
            self.manual_arm_pub.publish(Bool(data=True))
        elif packet.has(Button.DISARM):
            self.manual_arm_pub.publish(Bool(data=False))
        else:
            self.manual_arm_pub.publish(Bool(data=bool(packet.armed)))

        self.mode_pub.publish(String(data=MODE_NAMES.get(packet.mode, 'AUTO')))

        # ---- Mini ROV (keyboard, independent of the joystick above) ----
        lin = float(self.get_parameter('minirov_linear_gain').value)
        ang = float(self.get_parameter('minirov_angular_gain').value)
        twist = Twist()
        twist.linear.x = packet.rov_surge * lin
        # Hard zero, not packet.rov_sway: the Mini ROV cannot strafe (its
        # allocation matrix has an all-zero Fy row), so forwarding a sway
        # demand would only be discarded a layer later. Zeroing it here keeps
        # the topic honest for anyone reading /mini_rov/cmd_vel.
        twist.linear.y = 0.0
        twist.linear.z = packet.rov_heave * lin
        twist.angular.z = packet.rov_yaw * ang
        self.rov_cmd_pub.publish(twist)

        if packet.has(Button.MINIROV_ARM):
            self.rov_arm_pub.publish(Bool(data=True))
        elif packet.has(Button.MINIROV_DISARM):
            self.rov_arm_pub.publish(Bool(data=False))
        if packet.has(Button.MINIROV_ESTOP):
            self.rov_estop_pub.publish(Bool(data=True))

    def _apply_link_failsafe(self) -> None:
        if self._link_up:
            self._link_up = False
            self.get_logger().error(
                'Ground station link LOST — zeroing manual commands.')
            self._uplink_seq.reset()

        with self._pending_lock:
            self._pending_control = None

        # Keep publishing zeros so the mux's freshness check sees a live
        # publisher commanding nothing, rather than a silent one it must
        # time out on. Either path is safe; this one is explicit.
        self.manual_wrench_pub.publish(Wrench())
        self.rov_cmd_pub.publish(Twist())

        failsafe_mode = str(self.get_parameter('failsafe_mode').value).strip().upper()
        if failsafe_mode in ('AUTO', 'MANUAL'):
            self.mode_pub.publish(String(data=failsafe_mode))

    # ==================================================================== #
    #  MiniROV release
    # ==================================================================== #

    def _request_release(self) -> None:
        if not self.release_client.service_is_ready():
            self.get_logger().error(
                'Release requested but /auv/release_minirov is not available. '
                'Is minirov_release_node running?')
            return

        request = SetBool.Request()
        request.data = True
        future = self.release_client.call_async(request)
        future.add_done_callback(self._release_done)
        self.get_logger().warn('MiniROV RELEASE requested by the operator.')

    def _release_done(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - service errors must not kill the bridge
            self.get_logger().error(f'Release service call failed: {exc}')
            return
        self.get_logger().info(f'Release service replied: {response.message}')
        if response.success:
            with self._tlm_lock:
                self._tlm.minirov_released = True

    # ==================================================================== #

    def destroy_node(self) -> bool:
        self._running = False
        try:
            self._rx_sock.close()
        except OSError:
            pass
        try:
            self._tx_sock.close()
        except OSError:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CommsBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
