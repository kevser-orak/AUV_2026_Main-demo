#!/usr/bin/env python3
"""
Visual Servo Node — closes a yaw loop on the pool-floor track.

The detector is a plain OpenCV script, not a ROS node, so this node owns the
receiving end of the UDP link in opencv_line_detection/vision_telemetry.py and
turns its two outputs into a body wrench.

    run_vision.py  --udp:9100-->  visual_servo_node  --/control/wrench_visual-->  cmd_mux

Why a wrench and not a /control/target_yaw
------------------------------------------
Publishing a heading target would route this loop through the waypoint
tracker's IMU heading PID, which is exactly what the requirement rules out. The
vision error is already an angle *relative to the vehicle's nose* -- it is a
body-frame quantity with no absolute heading in it at all. Feeding it to an
absolute-heading controller would mean converting to absolute yaw using the
IMU, re-introducing every IMU bias the vision loop was supposed to sidestep.
So this node runs its OWN PID and emits torque directly. The two controllers
share code (auv_core.pid) but not one byte of state.

States
    IDLE       no vision telemetry seen yet. No thrust, no override.
    TRACKING   decision == TAKIP and the angle is usable: constant surge, and
               the path angle driven to zero by the dedicated yaw PID.
    STOPPED    decision == DUR. End of track. Zero thrust, override asserted.
               Latched: only /mission/resume leaves this state.
    LOST       telemetry stale, or arriving but unusable (valid=false).
               Zero thrust, override asserted. Clears itself when good
               telemetry returns, unless lost_latches is set.

Sign convention
    path_angle > 0 means the track centre lies to STARBOARD of the nose, so the
    vehicle must yaw right. In REP-103 body axes (x fwd, y port, z up) yawing
    right is a NEGATIVE torque.z. The PID error is (0 - path_angle), so a
    positive path_angle yields negative torque with positive gains -- correct
    without any extra negation. `yaw_sign` exists only to flip this wholesale if
    the hull's thruster wiring turns out mirrored; verify it in the pool with
    the vehicle on blocks before trusting it in open water.

Units
    path_angle is in DEGREES, and so are this node's PID gains (N*m per degree).
    The PID's `is_angular` flag is deliberately FALSE here: it wraps the
    derivative's error difference into +/-pi, which is meaningful for radians
    and nonsense for degrees -- it would wrap any frame-to-frame change beyond
    3.14 DEGREES. Do not copy the heading PID's is_angular=True into this loop.
"""

from __future__ import annotations

import math
import socket
from enum import Enum

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Wrench
from std_msgs.msg import Bool, Float64, String

from auv_core.pid import PIDController

# The wire format lives in auv_core so it is a built, installed artefact; the
# detector's own directory carries a symlink to this exact file, so both
# processes decode with one implementation and cannot drift apart.
from auv_core.vision_telemetry import (
    DECISION_FOLLOW, DECISION_STOP, MAX_DATAGRAM_BYTES,
    VisionPacketError, decode,
)


MODE_AUTO = 'AUTO'
MODE_MANUAL = 'MANUAL'
MODE_VISUAL = 'VISUAL'


class VState(Enum):
    IDLE = 'IDLE'
    TRACKING = 'TRACKING'
    STOPPED = 'STOPPED'
    LOST = 'LOST'


class VisualServoNode(Node):

    def __init__(self):
        super().__init__('visual_servo_node')

        # ------ Link ------
        self.declare_parameter('vision_bind_address', '127.0.0.1')
        self.declare_parameter('vision_port', 9100)
        self.declare_parameter('loop_rate_hz', 50.0)

        # ------ Dedicated visual yaw PID. Gains are N*m per DEGREE. ------
        self.declare_parameter('pid_visual_yaw_kp', 0.25)
        self.declare_parameter('pid_visual_yaw_ki', 0.01)
        self.declare_parameter('pid_visual_yaw_kd', 0.04)
        self.declare_parameter('pid_visual_yaw_deadzone_deg', 2.0)
        self.declare_parameter('pid_visual_yaw_max_torque', 8.0)
        self.declare_parameter('pid_visual_yaw_d_filter', 0.6)
        self.declare_parameter('yaw_sign', 1.0)

        # ------ Motion ------
        self.declare_parameter('surge_force_n', 8.0)
        self.declare_parameter('vertical_force_n', 0.0)
        # Above this |angle| the track is so far off that driving forward just
        # takes the vehicle further from it. Turn in place instead.
        self.declare_parameter('max_angle_for_surge_deg', 35.0)
        # Angles beyond this are treated as detector noise, not geometry.
        self.declare_parameter('max_valid_angle_deg', 80.0)

        # ------ Failsafe ------
        self.declare_parameter('vision_timeout_sec', 0.5)
        self.declare_parameter('stop_latches', True)
        self.declare_parameter('lost_latches', False)
        self.declare_parameter('arm_while_tracking', True)
        self.declare_parameter('state_log_period_sec', 1.0)

        rate = float(self.get_parameter('loop_rate_hz').value)
        self._dt = 1.0 / max(1.0, rate)

        # ------ Dedicated controller. Its own instance, its own integral. ------
        self.yaw_pid = PIDController(
            kp=float(self.get_parameter('pid_visual_yaw_kp').value),
            ki=float(self.get_parameter('pid_visual_yaw_ki').value),
            kd=float(self.get_parameter('pid_visual_yaw_kd').value),
            max_out=float(self.get_parameter('pid_visual_yaw_max_torque').value),
            min_out=-float(self.get_parameter('pid_visual_yaw_max_torque').value),
            deadzone=float(self.get_parameter('pid_visual_yaw_deadzone_deg').value),
            is_angular=False,   # degrees -- see the module docstring
            d_filter_alpha=float(self.get_parameter('pid_visual_yaw_d_filter').value),
        )

        # ------ State ------
        self.state = VState.IDLE
        self._state_entered_at = self.get_clock().now()
        self._mode = MODE_AUTO

        self._last_packet_time = None
        self._last_decision = ''
        self._last_angle = 0.0
        self._last_valid = False
        self._packets = 0
        self._rejected = 0
        self._log_accum = 0.0

        # ------ Socket ------
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        bind_addr = str(self.get_parameter('vision_bind_address').value)
        port = int(self.get_parameter('vision_port').value)
        self._sock.bind((bind_addr, port))

        # ------ Subscribers ------
        self.create_subscription(String, '/control/mode', self._mode_cb, 10)
        self.create_subscription(Bool, '/mission/resume', self._resume_cb, 10)

        # ------ Publishers ------
        self.wrench_pub = self.create_publisher(Wrench, '/control/wrench_visual', 10)
        self.override_pub = self.create_publisher(Bool, '/control/visual_override', 10)
        self.state_pub = self.create_publisher(String, '/perception/visual_state', 10)
        self.angle_pub = self.create_publisher(Float64, '/perception/path_angle', 10)
        self.arm_pub = self.create_publisher(Bool, '/control/arm_visual', 10)
        # Mirrored for the GCS telemetry pane, which already renders this topic.
        self.line_cmd_pub = self.create_publisher(String, '/perception/line_command', 10)

        self.timer = self.create_timer(self._dt, self._loop)
        self.get_logger().info(
            f'Visual Servo listening on udp://{bind_addr}:{port} at {rate:.0f} Hz. '
            f'Dedicated yaw PID, setpoint 0.0 deg.'
        )

    # ------------------------------------------------------------------ subs

    def _mode_cb(self, msg: String) -> None:
        mode = msg.data.strip().upper()
        if mode not in (MODE_AUTO, MODE_MANUAL, MODE_VISUAL) or mode == self._mode:
            return
        previous, self._mode = self._mode, mode
        self.get_logger().warn(f'Visual servo sees mode {previous} -> {mode}')
        if mode == MODE_MANUAL:
            # The pilot has the vehicle. Drop every accumulated term so that
            # handing control back does not apply a stale integral.
            self.yaw_pid.reset()
            self._enter(VState.IDLE)

    def _resume_cb(self, msg: Bool) -> None:
        if msg.data and self.state in (VState.STOPPED, VState.LOST):
            self.get_logger().info(f'Resume requested. Leaving {self.state.value}.')
            self.yaw_pid.reset()
            self._enter(VState.IDLE)

    # --------------------------------------------------------------- helpers

    def _enter(self, new_state: VState) -> None:
        if new_state is self.state:
            return
        self.get_logger().info(f'{self.state.value} -> {new_state.value}')
        self.state = new_state
        self._state_entered_at = self.get_clock().now()

    def _age_of_telemetry(self) -> float:
        if self._last_packet_time is None:
            return float('inf')
        return (self.get_clock().now() - self._last_packet_time).nanoseconds / 1e9

    def _drain_socket(self) -> None:
        """
        Consume every datagram queued since the last tick and keep the newest.

        The detector runs at camera rate and this loop at 50 Hz, so the queue is
        normally 0 or 1 deep. Draining rather than reading one keeps a slow tick
        from steering on an old frame.
        """
        while True:
            try:
                data, _ = self._sock.recvfrom(MAX_DATAGRAM_BYTES)
            except BlockingIOError:
                return
            except OSError as exc:
                self.get_logger().error(f'Vision socket error: {exc}',
                                        throttle_duration_sec=5.0)
                return

            try:
                pkt = decode(data)
            except VisionPacketError as exc:
                self._rejected += 1
                self.get_logger().warn(f'Dropped malformed vision packet: {exc}',
                                       throttle_duration_sec=2.0)
                continue

            self._packets += 1
            self._last_packet_time = self.get_clock().now()
            self._last_decision = pkt['decision']
            self._last_valid = bool(pkt['valid'])

            angle = pkt['path_angle']
            limit = float(self.get_parameter('max_valid_angle_deg').value)
            if abs(angle) > limit:
                # Geometry this extreme is a detector artefact. Treat the frame
                # as unusable rather than commanding a violent yaw on it.
                self._last_valid = False
                self.get_logger().warn(
                    f'path_angle {angle:.1f} deg exceeds +/-{limit:.0f} deg; '
                    f'frame marked invalid.', throttle_duration_sec=2.0)
                angle = max(-limit, min(limit, angle))
            self._last_angle = angle

    def _refresh_gains(self) -> None:
        self.yaw_pid.kp = float(self.get_parameter('pid_visual_yaw_kp').value)
        self.yaw_pid.ki = float(self.get_parameter('pid_visual_yaw_ki').value)
        self.yaw_pid.kd = float(self.get_parameter('pid_visual_yaw_kd').value)
        self.yaw_pid.deadzone = float(
            self.get_parameter('pid_visual_yaw_deadzone_deg').value)
        limit = abs(float(self.get_parameter('pid_visual_yaw_max_torque').value))
        self.yaw_pid.max_out = limit
        self.yaw_pid.min_out = -limit
        self.yaw_pid.d_filter_alpha = float(
            self.get_parameter('pid_visual_yaw_d_filter').value)

    # ------------------------------------------------------------ main loop

    def _loop(self) -> None:
        self._drain_socket()
        self._refresh_gains()

        if self._mode == MODE_MANUAL:
            # The pilot owns the vehicle. Publish an explicit zero and release
            # the override: a dead vision box must never be able to take thrust
            # away from a human who has taken over.
            self._publish(Wrench(), override=False, armed=False)
            return

        self._step_state_machine()

    def _step_state_machine(self) -> None:
        timeout = float(self.get_parameter('vision_timeout_sec').value)
        age = self._age_of_telemetry()
        stale = age > timeout

        # --- Latched terminal state: end of track ---
        if self.state is VState.STOPPED:
            self._run_stopped()
            return

        # --- DUR outranks everything else that is not already STOPPED ---
        if not stale and self._last_decision == DECISION_STOP:
            if self.state is not VState.STOPPED:
                self.get_logger().warn(
                    'Vision reports DUR (end of track). Zeroing all thrust.')
            self.yaw_pid.reset()
            self._enter(VState.STOPPED)
            self._run_stopped()
            return

        # --- Telemetry lost, or arriving but unusable ---
        if stale or not self._last_valid:
            if self.state is not VState.LOST:
                why = (f'no vision telemetry for {age:.2f}s'
                       if stale else 'vision reports no usable track geometry')
                self.get_logger().error(f'Visual failsafe: {why}. Zeroing all thrust.')
                self.yaw_pid.reset()
            self._enter(VState.LOST)
            self._run_lost()
            return

        # --- Good telemetry ---
        if self.state is VState.LOST and bool(self.get_parameter('lost_latches').value):
            self._run_lost()
            return

        if self._last_decision == DECISION_FOLLOW:
            self._enter(VState.TRACKING)
            self._run_tracking()
        else:
            # A decision we do not recognise ("PARKUR BULUNAMADI", or anything
            # a future detector invents) is not permission to move.
            if self.state is not VState.LOST:
                self.get_logger().warn(
                    f"Unrecognised vision decision '{self._last_decision}'. "
                    f'Holding zero thrust.', throttle_duration_sec=2.0)
                self.yaw_pid.reset()
            self._enter(VState.LOST)
            self._run_lost()

    # ------------------------------------------------------------- states

    def _run_tracking(self) -> None:
        # Setpoint is 0 degrees: we want the track centred on the nose.
        error = 0.0 - self._last_angle
        torque = self.yaw_pid.compute(error, self._dt)
        torque *= float(self.get_parameter('yaw_sign').value)

        # Do not drive forward while the track is far off to one side -- surge
        # there increases the cross-track error faster than the yaw loop can
        # remove it. Rotate in place until the nose is roughly on the line.
        surge_limit = float(self.get_parameter('max_angle_for_surge_deg').value)
        surge = float(self.get_parameter('surge_force_n').value)
        if abs(self._last_angle) > surge_limit:
            surge = 0.0

        wrench = Wrench()
        wrench.force.x = surge
        wrench.force.z = float(self.get_parameter('vertical_force_n').value)
        wrench.torque.z = torque

        armed = bool(self.get_parameter('arm_while_tracking').value)
        self._publish(wrench, override=False, armed=armed)

    def _run_stopped(self) -> None:
        self._zero_everything('DUR')

    def _run_lost(self) -> None:
        self._zero_everything('LOST')

    def _zero_everything(self, reason: str) -> None:
        """
        The hard override: all thrust outputs to zero.

        The zero wrench and the override flag are both published. The wrench
        alone would be enough if this node were the only source, but cmd_mux
        also carries the waypoint tracker's autonomous wrench -- the override
        flag is what makes the mux discard THAT one too. Belt and braces,
        deliberately: this is the path that stops the vehicle.
        """
        del reason
        self.yaw_pid.reset()
        self._publish(Wrench(), override=True, armed=False)

    def _publish(self, wrench: Wrench, override: bool, armed: bool) -> None:
        self.wrench_pub.publish(wrench)
        self.override_pub.publish(Bool(data=bool(override)))
        self.arm_pub.publish(Bool(data=bool(armed)))
        self.state_pub.publish(String(data=self.state.value))
        self.angle_pub.publish(Float64(data=float(self._last_angle)))
        self.line_cmd_pub.publish(String(data=self._last_decision or 'NONE'))
        self._log_throttled(wrench)

    # ---------------------------------------------------------- reporting

    def _log_throttled(self, wrench: Wrench) -> None:
        self._log_accum += self._dt
        period = float(self.get_parameter('state_log_period_sec').value)
        if period <= 0.0 or self._log_accum < period:
            return
        self._log_accum = 0.0
        self.get_logger().info(
            f'{self.state.value:<8} angle={self._last_angle:+6.1f}deg '
            f'surge={wrench.force.x:+5.1f}N yaw={wrench.torque.z:+5.2f}Nm '
            f'age={self._age_of_telemetry():.2f}s '
            f'rx={self._packets} bad={self._rejected}'
        )

    def destroy_node(self):
        try:
            self._sock.close()
        except OSError:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisualServoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
