# Copyright 2026 Huma AUV
"""
End-to-end test of the Mini ROV stack against the STM32F103 simulator.

Brings up the real production nodes - supervisor, PID, allocator, UART bridge,
IMU - with only the physical sensors and ESCs replaced, then drives them the way
the Jetson would and checks the whole chain:

    /mini_rov/arm + /mini_rov/cmd_vel
        -> supervisor arms
        -> PID produces a wrench
        -> allocator produces per-thruster commands
        -> bridge serialises them onto the UART
        -> simulator decodes them as DShot targets

and, just as importantly, that everything shuts down when the pilot link dies.

Note on style: every assertion waits for a *condition* while continuing to feed
the pilot link at 20 Hz, rather than driving for a fixed time and then sampling.
The supervisor disarms after 0.5 s of pilot silence by design, so any test that
stops publishing in order to "go and look" is measuring the failsafe instead of
the thing it meant to measure.
"""

import os
import sys
import time
import unittest
import uuid

from geometry_msgs.msg import Twist
import launch
import launch_ros.actions
from launch_ros.descriptions import ComposableNode
import launch_testing
import launch_testing.actions
from mini_rov_msgs.msg import RovStatus, StmTelemetry, ThrusterCommand
import pytest
import rclpy
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Bool

TOOLS_DIR = os.path.join(os.path.dirname(__file__), '..', 'tools')
SIMULATOR = os.path.join(TOOLS_DIR, 'stm32_simulator.py')

# Run on a private DDS domain derived from the PID. Without this the test joins
# whatever is on domain 0 - another developer's stack, a leftover container, a
# second copy of this very test - and starts seeing foreign /mini_rov/cmd_vel
# traffic, which silently keeps the pilot watchdog fed and makes the failsafe
# tests pass or fail at random. Set before rclpy.init() so both this process and
# every launched process inherit it.
os.environ['ROS_DOMAIN_ID'] = str(1 + os.getpid() % 100)

# Unique per run so parallel invocations cannot fight over the same symlink.
PORT_LINK = f'/tmp/ttyMiniRovStm32_{uuid.uuid4().hex[:8]}'

PILOT_PERIOD = 0.05  # 20 Hz, comfortably inside the 0.5 s pilot timeout


@pytest.mark.launch_test
def generate_test_description():
    simulator = launch.actions.ExecuteProcess(
        cmd=[sys.executable, SIMULATOR, '--link', PORT_LINK, '--boot-arming-time', '0.0'],
        output='screen',
        name='stm32_simulator',
    )

    container = launch_ros.actions.ComposableNodeContainer(
        name='mini_rov_container',
        namespace='mini_rov',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='mini_rov_control',
                plugin='mini_rov_control::SafetySupervisorNode',
                name='safety_supervisor',
                namespace='mini_rov',
                parameters=[{
                    'pilot_timeout': 0.5,
                    'stm32_timeout': 1.0,
                    'status_rate_hz': 50.0,
                }],
            ),
            ComposableNode(
                package='mini_rov_control',
                plugin='mini_rov_control::PidControllerNode',
                name='pid_controller',
                namespace='mini_rov',
                parameters=[{
                    'control_rate_hz': 50.0,
                    'max_surge_force': 30.0,
                    'max_heave_force': 30.0,
                    'max_yaw_torque': 5.0,
                    # Roll/pitch levelling would inject torque from the mock
                    # IMU's synthetic wobble and blur the axis-isolation tests.
                    # Those loops get their own coverage in test_pid.cpp.
                    'stabilize_roll': False,
                    'stabilize_pitch': False,
                    'hold_heading': False,
                }],
            ),
            ComposableNode(
                package='mini_rov_control',
                plugin='mini_rov_control::ThrusterAllocatorNode',
                name='thruster_allocator',
                namespace='mini_rov',
                parameters=[{'max_thrust_newtons': 30.0}],
            ),
            ComposableNode(
                package='mini_rov_hw',
                plugin='mini_rov_hw::Stm32BridgeNode',
                name='stm32_bridge',
                namespace='mini_rov',
                parameters=[{
                    'port': PORT_LINK,
                    'startup_delay': 0.5,
                    'tx_rate_hz': 50.0,
                    'battery_poll_rate_hz': 5.0,
                }],
            ),
            ComposableNode(
                package='mini_rov_hw',
                plugin='mini_rov_hw::Mpu9250Node',
                name='mpu9250',
                namespace='mini_rov',
                parameters=[{'use_mock': True, 'sample_rate_hz': 100.0}],
            ),
        ],
        output='screen',
    )

    return launch.LaunchDescription([
        simulator,
        # Let the simulator create its symlink before the bridge starts looking.
        launch.actions.TimerAction(period=1.5, actions=[container]),
        launch.actions.TimerAction(
            period=3.0, actions=[launch_testing.actions.ReadyToTest()]),
    ]), {'simulator': simulator, 'container': container}


def twist(*, x=0.0, y=0.0, z=0.0, yaw=0.0) -> Twist:
    message = Twist()
    message.linear.x = x
    message.linear.y = y
    message.linear.z = z
    message.angular.z = yaw
    return message


class TestMiniRovStack(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('mini_rov_integration_test')
        # Publishers live for the whole class: creating them per-test would pay
        # DDS discovery latency again each time and drop the first commands.
        cls.cmd_pub = cls.node.create_publisher(Twist, '/mini_rov/cmd_vel', 10)
        cls.arm_pub = cls.node.create_publisher(Bool, '/mini_rov/arm', 10)
        cls.estop_pub = cls.node.create_publisher(Bool, '/mini_rov/estop', 10)
        cls._spin_for(cls.node, 2.0)  # let discovery settle before the first test

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @staticmethod
    def _spin_for(node, seconds: float) -> None:
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)

    def tearDown(self):
        # Leave the vehicle disarmed and the estop clear for the next test.
        self.estop_pub.publish(Bool(data=False))
        self.arm_pub.publish(Bool(data=False))
        self._spin(0.4)

    # ------------------------------------------------------------------ #
    # helpers

    def _spin(self, seconds: float) -> None:
        self._spin_for(self.node, seconds)

    def _collect(self, msg_type, topic, duration):
        """Gather every message on `topic` for `duration` seconds."""
        received = []
        sub = self.node.create_subscription(
            msg_type, topic, received.append, 10)
        try:
            self._spin(duration)
        finally:
            self.node.destroy_subscription(sub)
        return received

    def _await(self, msg_type, topic, predicate, timeout=8.0, pilot=None):
        """
        Wait for a message satisfying `predicate`.

        While waiting, keep publishing `pilot` at 20 Hz so the supervisor's
        watchdog stays fed. Pass ``pilot=None`` to deliberately starve it.
        """
        inbox = []
        sub = self.node.create_subscription(msg_type, topic, inbox.append, 10)
        try:
            deadline = time.time() + timeout
            last_publish = 0.0
            while time.time() < deadline:
                if pilot is not None and time.time() - last_publish >= PILOT_PERIOD:
                    self.cmd_pub.publish(pilot)
                    last_publish = time.time()
                rclpy.spin_once(self.node, timeout_sec=0.02)
                while inbox:
                    message = inbox.pop(0)
                    if predicate(message):
                        return message
        finally:
            self.node.destroy_subscription(sub)
        return None

    def _arm(self) -> None:
        self.arm_pub.publish(Bool(data=True))
        self._spin(0.2)

    def _fly(self, command: Twist, predicate, timeout=8.0):
        """Arm, hold `command`, and wait for a matching ThrusterCommand."""
        self._arm()
        return self._await(
            ThrusterCommand, '/mini_rov/thrusters/cmd', predicate,
            timeout=timeout, pilot=command)

    # ------------------------------------------------------------------ #
    # sensors and links

    def test_01_imu_publishes_with_orientation(self):
        messages = self._collect(Imu, '/mini_rov/mpu9250/data', 1.5)
        self.assertGreater(len(messages), 20, 'mock IMU should run at ~100 Hz')

        sample = messages[-1]
        self.assertGreaterEqual(
            sample.orientation_covariance[0], 0.0,
            'the fused IMU topic must advertise a valid orientation')
        norm = (
            sample.orientation.w ** 2 + sample.orientation.x ** 2 +
            sample.orientation.y ** 2 + sample.orientation.z ** 2)
        self.assertAlmostEqual(norm, 1.0, places=4)

    def test_02_stm32_telemetry_arrives_over_the_uart(self):
        messages = self._collect(StmTelemetry, '/mini_rov/stm32_bridge/telemetry', 2.0)
        self.assertGreater(len(messages), 10, 'simulator sends telemetry at 20 Hz')

    def test_03_battery_is_polled_and_decoded(self):
        battery = self._await(
            BatteryState, '/mini_rov/battery', lambda msg: len(msg.cell_voltage) == 6,
            timeout=6.0)
        self.assertIsNotNone(battery, 'no battery response decoded')

        # Simulator taps read 4.05 V per cell cumulatively; the bridge converts
        # them back to per-cell voltages.
        for voltage in battery.cell_voltage:
            self.assertAlmostEqual(voltage, 4.05, delta=0.05)
        self.assertAlmostEqual(battery.voltage, 6 * 4.05, delta=0.2)
        self.assertGreater(battery.percentage, 0.5)

    def test_04_status_reports_healthy_links(self):
        status = self._await(
            RovStatus, '/mini_rov/status', lambda msg: msg.stm32_link_ok, timeout=8.0)
        self.assertIsNotNone(status, 'supervisor never saw the STM32 link come up')
        self.assertTrue(status.imu_ok)

    # ------------------------------------------------------------------ #
    # arming and the control chain

    def test_05_does_not_arm_without_an_arm_request(self):
        self.arm_pub.publish(Bool(data=False))
        self._spin(0.3)

        armed = self._await(
            ThrusterCommand, '/mini_rov/thrusters/cmd', lambda msg: msg.armed,
            timeout=2.0, pilot=twist(x=1.0))
        self.assertIsNone(armed, 'vehicle armed without an arm request')

        commands = self._collect(ThrusterCommand, '/mini_rov/thrusters/cmd', 0.5)
        self.assertTrue(commands, 'allocator stopped publishing entirely')
        for command in commands:
            self.assertFalse(command.armed)
            self.assertEqual(list(command.thrust), [0.0, 0.0, 0.0, 0.0])

    def test_06_surge_drives_both_horizontal_thrusters(self):
        command = self._fly(
            twist(x=1.0), lambda msg: msg.armed and msg.thrust[0] > 0.1)
        self.assertIsNotNone(command, 'surge never reached the thrusters')

        self.assertGreater(command.thrust[1], 0.1, 'M1 should push forward too')
        self.assertAlmostEqual(
            command.thrust[0], command.thrust[1], delta=0.05,
            msg='surge must be symmetric across the horizontal pair')
        self.assertAlmostEqual(command.thrust[2], 0.0, delta=0.05)
        self.assertAlmostEqual(command.thrust[3], 0.0, delta=0.05)

    def test_07_yaw_drives_horizontal_thrusters_in_opposition(self):
        command = self._fly(
            twist(yaw=1.0), lambda msg: msg.armed and abs(msg.thrust[0]) > 0.05)
        self.assertIsNotNone(command, 'yaw never reached the thrusters')

        self.assertAlmostEqual(
            command.thrust[0], -command.thrust[1], delta=0.05,
            msg='yaw must be differential across the horizontal pair')

    def test_08_heave_drives_both_vertical_thrusters(self):
        command = self._fly(
            twist(z=1.0), lambda msg: msg.armed and msg.thrust[2] > 0.1)
        self.assertIsNotNone(command, 'heave never reached the thrusters')

        self.assertGreater(command.thrust[3], 0.1, 'M3 should lift too')
        self.assertAlmostEqual(
            command.thrust[2], command.thrust[3], delta=0.05,
            msg='heave must be symmetric across the vertical pair')
        self.assertAlmostEqual(command.thrust[0], 0.0, delta=0.05)

    def test_09_unreachable_sway_produces_no_thrust(self):
        # The default 4-thruster layout cannot sway. The allocator must drop the
        # demand rather than smearing it onto the axes that do work.
        command = self._fly(
            twist(y=1.0), lambda msg: msg.armed, timeout=6.0)
        self.assertIsNotNone(command, 'never armed')
        for index, value in enumerate(command.thrust):
            self.assertAlmostEqual(
                value, 0.0, delta=0.05,
                msg=f'sway leaked into thruster {index}')

    # ------------------------------------------------------------------ #
    # failsafes

    def test_10_pilot_timeout_disarms_the_vehicle(self):
        armed = self._fly(twist(x=1.0), lambda msg: msg.armed)
        self.assertIsNotNone(armed, 'never armed')

        # Stop feeding the pilot link - the tether just died. `pilot=None` is
        # the whole point of this test.
        status = self._await(
            RovStatus, '/mini_rov/status', lambda msg: not msg.armed,
            timeout=4.0, pilot=None)
        self.assertIsNotNone(status, 'pilot timeout never disarmed the vehicle')
        self.assertEqual(status.failsafe, RovStatus.FAILSAFE_PILOT_TIMEOUT)
        self.assertFalse(status.pilot_link_ok)

        commands = self._collect(ThrusterCommand, '/mini_rov/thrusters/cmd', 0.5)
        self.assertTrue(commands)
        self.assertFalse(commands[-1].armed)
        self.assertEqual(list(commands[-1].thrust), [0.0, 0.0, 0.0, 0.0])

    def test_11_estop_latches_until_rearmed(self):
        armed = self._fly(twist(x=1.0), lambda msg: msg.armed)
        self.assertIsNotNone(armed, 'never armed')

        self.estop_pub.publish(Bool(data=True))

        # Keep flying the stick; the estop must override it anyway.
        status = self._await(
            RovStatus, '/mini_rov/status',
            lambda msg: msg.failsafe == RovStatus.FAILSAFE_ESTOP,
            timeout=4.0, pilot=twist(x=1.0))
        self.assertIsNotNone(status, 'emergency stop was not latched')
        self.assertFalse(status.armed)

        # Clearing the estop alone must NOT bring the thrusters back.
        self.estop_pub.publish(Bool(data=False))
        still_disarmed = self._await(
            RovStatus, '/mini_rov/status', lambda msg: msg.armed,
            timeout=1.5, pilot=twist(x=1.0))
        self.assertIsNone(
            still_disarmed, 'clearing the estop must not re-arm on its own')

        # An explicit re-arm does.
        recovered = self._fly(twist(x=1.0), lambda msg: msg.armed, timeout=5.0)
        self.assertIsNotNone(recovered, 're-arm should recover from the estop')

    def test_12_stack_recovers_after_a_pilot_dropout(self):
        armed = self._fly(twist(x=1.0), lambda msg: msg.armed)
        self.assertIsNotNone(armed)

        dropped = self._await(
            RovStatus, '/mini_rov/status', lambda msg: not msg.armed,
            timeout=4.0, pilot=None)
        self.assertIsNotNone(dropped, 'never disarmed on dropout')

        # The tether comes back; the vehicle must fly again without a restart.
        recovered = self._await(
            ThrusterCommand, '/mini_rov/thrusters/cmd',
            lambda msg: msg.armed and msg.thrust[0] > 0.1,
            timeout=5.0, pilot=twist(x=1.0))
        self.assertIsNotNone(recovered, 'stack did not recover after reconnect')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_nodes_exit_cleanly(self, proc_info, container):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15], process=container)

    def test_simulator_cleans_up_its_symlink(self):
        self.assertFalse(
            os.path.exists(PORT_LINK), 'simulator left its symlink behind')
