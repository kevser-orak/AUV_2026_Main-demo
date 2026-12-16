#!/usr/bin/env python3
# Copyright 2026 Huma AUV
"""
Keyboard pilot for bench testing the Mini ROV.

Stands in for the ground station's joystick so the stack can be flown without a
Jetson. It publishes on exactly the topics the Jetson uses, so anything that
works here works with the real pilot chain.

    ros2 run mini_rov_bringup keyboard_teleop.py

Controls
    w / s      surge forward / back        i / k    heave up / down
    a / d      yaw left / right            j / l    sway left / right
    space      all axes to zero            r        ARM
    f          DISARM                      x        EMERGENCY STOP
    - / =      decrease / increase gain    q        quit

Commands repeat at 20 Hz for as long as the node runs, which is what keeps the
supervisor's pilot watchdog fed. Stop the node and the ROV disarms on its own.
"""

from __future__ import annotations

import contextlib
import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

AXIS_KEYS = {
    'w': ('linear', 'x', 1.0),
    's': ('linear', 'x', -1.0),
    'j': ('linear', 'y', 1.0),
    'l': ('linear', 'y', -1.0),
    'i': ('linear', 'z', 1.0),
    'k': ('linear', 'z', -1.0),
    'a': ('angular', 'z', 1.0),
    'd': ('angular', 'z', -1.0),
}


class KeyboardTeleop(Node):
    def __init__(self) -> None:
        super().__init__('keyboard_teleop')

        self._cmd_pub = self.create_publisher(Twist, '/mini_rov/cmd_vel', 10)
        self._arm_pub = self.create_publisher(Bool, '/mini_rov/arm', 10)
        self._estop_pub = self.create_publisher(Bool, '/mini_rov/estop', 10)

        self._cmd = Twist()
        self._gain = 0.5
        self._timer = self.create_timer(0.05, self._publish)  # 20 Hz

    def _publish(self) -> None:
        self._cmd_pub.publish(self._cmd)

    def _zero(self) -> None:
        self._cmd = Twist()

    def handle_key(self, key: str) -> bool:
        """Return False to quit."""
        if key == 'q':
            return False

        if key in AXIS_KEYS:
            group, axis, sign = AXIS_KEYS[key]
            vector = getattr(self._cmd, group)
            setattr(vector, axis, sign * self._gain)
        elif key == ' ':
            self._zero()
        elif key == 'r':
            self._arm_pub.publish(Bool(data=True))
            self.get_logger().info('ARM requested')
        elif key == 'f':
            self._zero()
            self._arm_pub.publish(Bool(data=False))
            self.get_logger().info('DISARM requested')
        elif key == 'x':
            self._zero()
            self._estop_pub.publish(Bool(data=True))
            self.get_logger().warning('EMERGENCY STOP sent')
        elif key in ('=', '+'):
            self._gain = min(1.0, self._gain + 0.1)
            self.get_logger().info(f'gain {self._gain:.1f}')
        elif key == '-':
            self._gain = max(0.1, self._gain - 0.1)
            self.get_logger().info(f'gain {self._gain:.1f}')
        return True

    def shutdown(self) -> None:
        self._zero()
        self._publish()
        self._arm_pub.publish(Bool(data=False))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KeyboardTeleop()
    print(__doc__)

    settings = None
    if sys.stdin.isatty():
        settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if settings is None:
                continue
            if select.select([sys.stdin], [], [], 0.0)[0]:
                if not node.handle_key(sys.stdin.read(1)):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        with contextlib.suppress(Exception):
            node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
