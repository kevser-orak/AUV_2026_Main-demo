#!/usr/bin/env python3
"""
Command Multiplexer — arbitrates between autonomous, visual and manual control.

    /control/wrench_auto    (waypoint tracker, full 6-DOF)   ─┐
    /control/wrench_visual  (visual servo, surge + yaw)      ─┤
    /control/wrench_stab    (waypoint tracker, roll+pitch)   ─┼─▶ /control/wrench
    /control/wrench_manual  (GCS joystick, via comms bridge) ─┘

In AUTO the autonomous wrench passes straight through. In VISUAL the visual
servo's wrench is summed with the stabilisation torques, so the vision loop
steers while roll/pitch stay actively levelled. In MANUAL the pilot's wrench is
summed with the same stabilisation torques, so manual flying keeps active
attitude stabilisation instead of handing the pilot a bare vehicle.

Visual override
    `/control/visual_override` is a hard stop asserted by the visual servo when
    the track ends (DUR) or its telemetry dies. While it is latched the mux
    publishes a zero wrench and disarms, discarding BOTH autonomous sources —
    that is the point of routing it here rather than letting the visual node
    merely publish zeros: the waypoint tracker is still publishing a perfectly
    valid `/control/wrench_auto`, and something has to throw it away.

    MANUAL is deliberately exempt. A pilot who has taken the vehicle must not
    lose thrust because the vision box died; the human is the last failsafe,
    not a client of the failing subsystem.

    The override is treated as asserted when its own topic goes stale, so a
    visual servo that crashes fails closed rather than silently releasing the
    stop it was holding.

This node is the only publisher of `/control/wrench` and `/control/arm` once it
is running, and it publishes on its own timer — the thruster allocator and the
hardware bridge therefore never see a stale command, only a zero one.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Wrench
from std_msgs.msg import Bool, String

MODE_AUTO = 'AUTO'
MODE_MANUAL = 'MANUAL'
MODE_VISUAL = 'VISUAL'

VALID_MODES = (MODE_AUTO, MODE_MANUAL, MODE_VISUAL)


def _zero_wrench() -> Wrench:
    return Wrench()


class CmdMuxNode(Node):

    def __init__(self):
        super().__init__('cmd_mux')

        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('auto_timeout_sec', 1.0)
        self.declare_parameter('manual_timeout_sec', 0.5)
        self.declare_parameter('stab_timeout_sec', 1.0)
        self.declare_parameter('visual_timeout_sec', 0.5)
        # How long a visual_override message stays trusted. Past this the mux
        # assumes the visual servo has died and holds the stop asserted.
        self.declare_parameter('override_timeout_sec', 1.0)
        self.declare_parameter('initial_mode', MODE_AUTO)
        # Whether the mux is allowed to arm on its own. The mission and the GCS
        # both publish arm intent; the mux latches the most recent one.
        self.declare_parameter('start_armed', False)

        rate = float(self.get_parameter('publish_rate_hz').value)

        self._mode = str(self.get_parameter('initial_mode').value).strip().upper()
        if self._mode not in VALID_MODES:
            self._mode = MODE_AUTO

        self._auto = _zero_wrench()
        self._stab = _zero_wrench()
        self._manual = _zero_wrench()
        self._visual = _zero_wrench()

        now = self.get_clock().now()
        self._auto_stamp = now
        self._stab_stamp = now
        self._manual_stamp = now
        # Deliberately NOT `now`: until the visual servo actually speaks, its
        # channel must read as stale rather than as a fresh zero.
        self._visual_stamp = None
        self._override_stamp = None
        self._visual_override = False

        self._estop = False
        self._armed = bool(self.get_parameter('start_armed').value)
        # Arm intent from whichever source currently owns the vehicle.
        self._auto_arm = False
        self._manual_arm = False
        self._visual_arm = False

        # ------ Subscribers ------
        self.create_subscription(Wrench, '/control/wrench_auto', self._auto_cb, 10)
        self.create_subscription(Wrench, '/control/wrench_stab', self._stab_cb, 10)
        self.create_subscription(Wrench, '/control/wrench_manual', self._manual_cb, 10)
        self.create_subscription(Wrench, '/control/wrench_visual', self._visual_cb, 10)
        self.create_subscription(Bool, '/control/visual_override', self._override_cb, 10)
        self.create_subscription(Bool, '/control/arm_visual', self._visual_arm_cb, 10)
        self.create_subscription(String, '/control/mode', self._mode_cb, 10)
        self.create_subscription(Bool, '/control/estop', self._estop_cb, 10)
        # Arm requests. The mission owns /control/arm_auto, the GCS owns
        # /control/arm_manual; whichever matches the active mode wins.
        self.create_subscription(Bool, '/control/arm_auto', self._auto_arm_cb, 10)
        self.create_subscription(Bool, '/control/arm_manual', self._manual_arm_cb, 10)

        # ------ Publishers ------
        self.wrench_pub = self.create_publisher(Wrench, '/control/wrench', 10)
        self.arm_pub = self.create_publisher(Bool, '/control/arm', 10)
        self.active_pub = self.create_publisher(String, '/control/active_source', 10)

        self.timer = self.create_timer(1.0 / max(1.0, rate), self._tick)
        self.get_logger().info(
            f'Command Mux running at {rate:.0f} Hz in {self._mode} mode.')

    # ------------------------------------------------------------------ subs

    def _auto_cb(self, msg: Wrench) -> None:
        self._auto = msg
        self._auto_stamp = self.get_clock().now()

    def _stab_cb(self, msg: Wrench) -> None:
        self._stab = msg
        self._stab_stamp = self.get_clock().now()

    def _manual_cb(self, msg: Wrench) -> None:
        self._manual = msg
        self._manual_stamp = self.get_clock().now()

    def _visual_cb(self, msg: Wrench) -> None:
        self._visual = msg
        self._visual_stamp = self.get_clock().now()

    def _override_cb(self, msg: Bool) -> None:
        asserted = bool(msg.data)
        if asserted and not self._visual_override:
            self.get_logger().error(
                'VISUAL OVERRIDE asserted — zeroing all thrust and disarming.')
        elif not asserted and self._visual_override:
            self.get_logger().warn('Visual override released.')
        self._visual_override = asserted
        self._override_stamp = self.get_clock().now()

    def _visual_arm_cb(self, msg: Bool) -> None:
        self._visual_arm = bool(msg.data)

    def _mode_cb(self, msg: String) -> None:
        mode = msg.data.strip().upper()
        if mode not in VALID_MODES or mode == self._mode:
            return
        self._mode = mode
        self.get_logger().warn(f'Control mode → {mode}')

    def _estop_cb(self, msg: Bool) -> None:
        if msg.data and not self._estop:
            self.get_logger().error('EMERGENCY STOP latched. Disarming.')
        elif not msg.data and self._estop:
            self.get_logger().warn('Emergency stop cleared.')
        self._estop = bool(msg.data)

    def _auto_arm_cb(self, msg: Bool) -> None:
        self._auto_arm = bool(msg.data)

    def _manual_arm_cb(self, msg: Bool) -> None:
        self._manual_arm = bool(msg.data)

    # --------------------------------------------------------------- helpers

    def _age(self, stamp) -> float:
        if stamp is None:
            return float('inf')
        return (self.get_clock().now() - stamp).nanoseconds / 1e9

    def _override_active(self) -> bool:
        """
        True when thrust must be zeroed on the visual servo's authority.

        Fails closed twice over: the flag is honoured when it is set, AND when
        the visual servo has stopped saying anything at all after having spoken
        once. A crashed override publisher therefore keeps the stop asserted
        instead of quietly releasing it.
        """
        if self._override_stamp is None:
            return False        # the visual servo has never run; not its call
        if self._age(self._override_stamp) > float(
                self.get_parameter('override_timeout_sec').value):
            return True         # it spoke, then died — hold the stop
        return self._visual_override

    @staticmethod
    def _sum(a: Wrench, b: Wrench) -> Wrench:
        out = Wrench()
        out.force.x = a.force.x + b.force.x
        out.force.y = a.force.y + b.force.y
        out.force.z = a.force.z + b.force.z
        out.torque.x = a.torque.x + b.torque.x
        out.torque.y = a.torque.y + b.torque.y
        out.torque.z = a.torque.z + b.torque.z
        return out

    # ------------------------------------------------------------------ tick

    def _tick(self) -> None:
        if self._estop:
            self.wrench_pub.publish(_zero_wrench())
            self.arm_pub.publish(Bool(data=False))
            self.active_pub.publish(String(data='ESTOP'))
            return

        # The visual override outranks both autonomous sources but never the
        # pilot — see the module docstring.
        if self._mode != MODE_MANUAL and self._override_active():
            self.wrench_pub.publish(_zero_wrench())
            self.arm_pub.publish(Bool(data=False))
            self.active_pub.publish(String(data='VISUAL_OVERRIDE'))
            self._armed = False
            self.get_logger().warn(
                'Visual override active — all thrust zeroed.',
                throttle_duration_sec=2.0)
            return

        if self._mode == MODE_VISUAL:
            fresh = self._age(self._visual_stamp) <= float(
                self.get_parameter('visual_timeout_sec').value)
            if fresh:
                stab_fresh = self._age(self._stab_stamp) <= float(
                    self.get_parameter('stab_timeout_sec').value)
                wrench = self._sum(self._visual, self._stab) if stab_fresh else self._visual
                source = 'VISUAL'
            else:
                wrench = _zero_wrench()
                source = 'VISUAL_STALE'
                self.get_logger().warn(
                    'Visual command stale — holding zero wrench.',
                    throttle_duration_sec=2.0)
            armed = self._visual_arm and fresh
            self._armed = armed
            self.wrench_pub.publish(wrench)
            self.arm_pub.publish(Bool(data=armed))
            self.active_pub.publish(String(data=source))
            return

        if self._mode == MODE_MANUAL:
            fresh = self._age(self._manual_stamp) <= float(
                self.get_parameter('manual_timeout_sec').value)
            if fresh:
                stab_fresh = self._age(self._stab_stamp) <= float(
                    self.get_parameter('stab_timeout_sec').value)
                wrench = self._sum(self._manual, self._stab) if stab_fresh else self._manual
                source = 'MANUAL'
            else:
                # Pilot input has gone stale — the tether or the GCS died.
                wrench = _zero_wrench()
                source = 'MANUAL_STALE'
                self.get_logger().warn(
                    'Manual command stale — holding zero wrench.',
                    throttle_duration_sec=2.0)
            armed = self._manual_arm
        else:
            fresh = self._age(self._auto_stamp) <= float(
                self.get_parameter('auto_timeout_sec').value)
            if fresh:
                wrench = self._auto
                source = 'AUTO'
            else:
                wrench = _zero_wrench()
                source = 'AUTO_STALE'
                self.get_logger().warn(
                    'Autonomous command stale — holding zero wrench.',
                    throttle_duration_sec=2.0)
            armed = self._auto_arm

        self._armed = armed
        self.wrench_pub.publish(wrench)
        self.arm_pub.publish(Bool(data=armed))
        self.active_pub.publish(String(data=source))


def main(args=None):
    rclpy.init(args=args)
    node = CmdMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
