#!/usr/bin/env python3
"""
MiniROV Solenoid Release Node
==============================
Provides a ROS 2 Service to trigger the solenoid mechanism on the AUV,
releasing the miniROV from the main vehicle.

The node publishes a Bool command on `/control/solenoid` which is read by
the hw_bridge_node and relayed to the STM32 over the serial protocol.

Usage:
    # Start the node
    ros2 run auv_core minirov_release_node

    # Trigger the release from a terminal or another node
    ros2 service call /auv/release_minirov std_srvs/srv/SetBool "{data: true}"

    # Retract the solenoid (if mechanism supports it)
    ros2 service call /auv/release_minirov std_srvs/srv/SetBool "{data: false}"
"""
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from std_msgs.msg import Bool


class MinirovReleaseNode(Node):
    def __init__(self):
        super().__init__('minirov_release_node')

        # Parameters
        self.declare_parameter('hold_duration_sec', 3.0)
        self.declare_parameter('auto_retract', True)

        # Publisher: sends the solenoid state to the hw_bridge
        # The hw_bridge_node will include this in its serial packet to the STM32
        self.solenoid_pub = self.create_publisher(Bool, '/control/solenoid', 10)

        # Service: external nodes (mission planner, tower) call this to trigger release
        self.release_srv = self.create_service(
            SetBool,
            '/auv/release_minirov',
            self.release_callback
        )

        # Internal state
        self.is_released = False
        self.retract_timer = None

        self.get_logger().info('MiniROV Release Node initialized.')
        self.get_logger().info('  Call /auv/release_minirov (SetBool) to trigger solenoid.')

    def release_callback(self, request, response):
        if request.data:
            # RELEASE: Energize solenoid
            self._set_solenoid(True)
            hold_duration = self.get_parameter('hold_duration_sec').value
            auto_retract = self.get_parameter('auto_retract').value

            if auto_retract:
                # Cancel any existing retract timer
                if self.retract_timer is not None:
                    self.retract_timer.cancel()
                    self.retract_timer = None

                # Schedule automatic retraction
                self.retract_timer = self.create_timer(
                    hold_duration,
                    self._auto_retract_callback
                )

                response.success = True
                response.message = (
                    f'Solenoid ENERGIZED. MiniROV releasing. '
                    f'Auto-retract in {hold_duration:.1f}s.'
                )
                self.get_logger().info(response.message)
            else:
                response.success = True
                response.message = (
                    'Solenoid ENERGIZED. MiniROV releasing. '
                    'Auto-retract is OFF — call with data=false to retract manually.'
                )
                self.get_logger().info(response.message)
        else:
            # RETRACT: De-energize solenoid
            self._set_solenoid(False)

            # Cancel any pending auto-retract timer
            if self.retract_timer is not None:
                self.retract_timer.cancel()
                self.retract_timer = None

            response.success = True
            response.message = 'Solenoid DE-ENERGIZED. Mechanism retracted.'
            self.get_logger().info(response.message)

        return response

    def _set_solenoid(self, state: bool):
        """Publish the solenoid state to the hw_bridge."""
        msg = Bool()
        msg.data = state
        self.solenoid_pub.publish(msg)
        self.is_released = state

    def _auto_retract_callback(self):
        """Called once after the hold duration to automatically retract."""
        self.get_logger().info('Hold duration elapsed. Auto-retracting solenoid.')
        self._set_solenoid(False)

        # One-shot: cancel the timer after it fires
        if self.retract_timer is not None:
            self.retract_timer.cancel()
            self.retract_timer = None


def main(args=None):
    rclpy.init(args=args)
    node = MinirovReleaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
