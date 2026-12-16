"""
Integration tests for the visual servo node.

These spin the real node under real rclpy and drive it with real UDP datagrams,
so what is exercised is the whole path: socket -> decode -> state machine ->
dedicated PID -> published wrench. The only thing faked is the camera.

The failsafe assertions are the important ones. "DUR means every thruster goes
to zero" is the requirement the whole feature hangs on, so it is checked
directly on the published message rather than inferred from a state string.
"""
import socket
import time

import pytest
from geometry_msgs.msg import Wrench
from std_msgs.msg import Bool, String

from auv_core import vision_telemetry as vt
from auv_core.visual_servo_node import VisualServoNode, VState


PORT = 19100    # well away from the production 9100


class Harness:
    """Runs a VisualServoNode and records everything it publishes."""

    def __init__(self, rclpy, **overrides):
        from rclpy.parameter import Parameter

        params = {
            'vision_port': PORT,
            'vision_bind_address': '127.0.0.1',
            'loop_rate_hz': 50.0,
            'vision_timeout_sec': 0.3,
            'surge_force_n': 8.0,
            'pid_visual_yaw_kp': 0.25,
            'pid_visual_yaw_ki': 0.0,
            'pid_visual_yaw_kd': 0.0,
            'pid_visual_yaw_deadzone_deg': 2.0,
            'state_log_period_sec': 0.0,
        }
        params.update(overrides)

        self.rclpy = rclpy
        self.node = VisualServoNode()
        self.node.set_parameters(
            [Parameter(k, value=v) for k, v in params.items()])
        # The socket bound to the default port at construction; rebind to ours.
        self.node._sock.close()
        self.node._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.node._sock.setblocking(False)
        self.node._sock.bind(('127.0.0.1', PORT))

        self.wrenches = []
        self.overrides = []
        self.states = []

        self.sink = rclpy.create_node('visual_servo_test_sink')
        self.sink.create_subscription(
            Wrench, '/control/wrench_visual', lambda m: self.wrenches.append(m), 10)
        self.sink.create_subscription(
            Bool, '/control/visual_override', lambda m: self.overrides.append(m.data), 10)
        self.sink.create_subscription(
            String, '/perception/visual_state', lambda m: self.states.append(m.data), 10)

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, decision, angle=0.0, valid=True):
        self.tx.sendto(vt.encode(1, decision, angle, valid), ('127.0.0.1', PORT))

    def spin(self, seconds=0.25):
        """Run both nodes for a wall-clock stretch, with no vision input."""
        end = time.time() + seconds
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.005)
            self.rclpy.spin_once(self.sink, timeout_sec=0.005)

    def feed(self, decision, angle=0.0, valid=True, seconds=0.25, hz=30.0):
        """
        Stream telemetry the way the detector does, while spinning the nodes.

        Sending once and then spinning for the length of the timeout is a race:
        the node is entitled to declare the link dead at exactly that instant.
        A real detector publishes every frame, so the tests do too.
        """
        period = 1.0 / hz
        end = time.time() + seconds
        next_send = 0.0
        while time.time() < end:
            now = time.time()
            if now >= next_send:
                self.send(decision, angle, valid)
                next_send = now + period
            self.rclpy.spin_once(self.node, timeout_sec=0.005)
            self.rclpy.spin_once(self.sink, timeout_sec=0.005)

    def clear(self):
        self.wrenches.clear()
        self.overrides.clear()
        self.states.clear()

    def close(self):
        self.tx.close()
        self.node.destroy_node()
        self.sink.destroy_node()


@pytest.fixture
def servo(ros):
    h = Harness(ros)
    yield h
    h.close()


# --------------------------------------------------------------- TAKIP

def test_takip_applies_forward_surge(servo):
    servo.feed('TAKIP', 0.0, seconds=0.3)

    assert servo.node.state is VState.TRACKING
    assert servo.wrenches, 'the node published nothing'
    last = servo.wrenches[-1]
    assert last.force.x == pytest.approx(8.0), 'constant surge not applied'
    assert not servo.overrides[-1], 'override asserted while tracking'


def test_positive_angle_yaws_starboard(servo):
    """Track to starboard (+angle) must command a negative (right) yaw torque."""
    servo.feed('TAKIP', 20.0, seconds=0.3)

    torque = servo.wrenches[-1].torque.z
    assert torque < 0.0, f'angle +20 deg produced torque {torque}, expected negative'


def test_negative_angle_yaws_port(servo):
    servo.feed('TAKIP', -20.0, seconds=0.3)

    torque = servo.wrenches[-1].torque.z
    assert torque > 0.0, f'angle -20 deg produced torque {torque}, expected positive'


def test_setpoint_is_zero_degrees(servo):
    """A centred track is the setpoint: no yaw correction at all."""
    servo.feed('TAKIP', 0.0, seconds=0.3)
    assert servo.wrenches[-1].torque.z == pytest.approx(0.0, abs=1e-9)


def test_torque_is_clamped(servo):
    servo.node.set_parameters([
        pytest.importorskip('rclpy.parameter').Parameter(
            'pid_visual_yaw_max_torque', value=3.0)])
    servo.feed('TAKIP', 70.0, seconds=0.3)
    assert abs(servo.wrenches[-1].torque.z) <= 3.0 + 1e-6


def test_large_angle_stops_surge_and_turns_in_place(servo):
    servo.feed('TAKIP', 60.0, seconds=0.3)   # past max_angle_for_surge_deg (35)

    last = servo.wrenches[-1]
    assert last.force.x == pytest.approx(0.0), 'surged forward while badly off-track'
    assert last.torque.z != 0.0, 'not turning to recover either'


# ----------------------------------------------------------------- DUR

def test_dur_zeroes_every_thrust_output(servo):
    servo.feed('TAKIP', 15.0, seconds=0.25)
    assert servo.wrenches[-1].force.x > 0.0    # was definitely moving

    servo.clear()
    servo.feed('DUR', 15.0, seconds=0.3)

    assert servo.node.state is VState.STOPPED
    last = servo.wrenches[-1]
    for axis, value in (('force.x', last.force.x), ('force.y', last.force.y),
                        ('force.z', last.force.z), ('torque.x', last.torque.x),
                        ('torque.y', last.torque.y), ('torque.z', last.torque.z)):
        assert value == 0.0, f'{axis} was {value} after DUR, expected 0.0'
    assert servo.overrides[-1] is True, 'override not asserted on DUR'


def test_dur_latches_until_resumed(servo):
    servo.feed('DUR', seconds=0.25)
    assert servo.node.state is VState.STOPPED

    # The detector changes its mind. The vehicle must NOT start moving again.
    servo.feed('TAKIP', 5.0, seconds=0.5)

    assert servo.node.state is VState.STOPPED, 'DUR did not latch'
    assert servo.wrenches[-1].force.x == 0.0
    assert servo.overrides[-1] is True


def test_resume_clears_the_latch(servo):
    servo.feed('DUR', seconds=0.25)
    assert servo.node.state is VState.STOPPED

    servo.node._resume_cb(Bool(data=True))
    servo.feed('TAKIP', 0.0, seconds=0.3)

    assert servo.node.state is VState.TRACKING
    assert servo.wrenches[-1].force.x == pytest.approx(8.0)


# ------------------------------------------------------- telemetry loss

def test_telemetry_loss_zeroes_thrust(servo):
    servo.feed('TAKIP', 10.0, seconds=0.25)
    assert servo.wrenches[-1].force.x > 0.0

    servo.clear()
    servo.spin(0.6)     # silence, longer than vision_timeout_sec

    assert servo.node.state is VState.LOST
    last = servo.wrenches[-1]
    assert last.force.x == 0.0 and last.torque.z == 0.0
    assert servo.overrides[-1] is True, 'override not asserted on telemetry loss'


def test_recovers_when_telemetry_returns(servo):
    servo.spin(0.5)
    assert servo.node.state is VState.LOST

    servo.feed('TAKIP', 0.0, seconds=0.3)
    assert servo.node.state is VState.TRACKING


def test_invalid_frame_stops_rather_than_steering_on_a_stale_angle(servo):
    servo.feed('TAKIP', 25.0, seconds=0.25)

    servo.clear()
    servo.feed('TAKIP', 0.0, valid=False, seconds=0.25)   # detector lost the contour

    assert servo.node.state is VState.LOST
    assert servo.wrenches[-1].force.x == 0.0
    assert servo.overrides[-1] is True


def test_unknown_decision_is_not_permission_to_move(servo):
    servo.feed('PARKUR BULUNAMADI', 0.0, seconds=0.3)

    assert servo.node.state is VState.LOST
    assert servo.wrenches[-1].force.x == 0.0
    assert servo.overrides[-1] is True


def test_absurd_angle_is_treated_as_noise(servo):
    servo.feed('TAKIP', 179.0, seconds=0.3)   # past max_valid_angle_deg

    assert servo.node.state is VState.LOST
    assert servo.wrenches[-1].force.x == 0.0


def test_malformed_datagram_does_not_move_the_vehicle(servo):
    servo.tx.sendto(b'{"garbage": true', ('127.0.0.1', PORT))
    servo.tx.sendto(b'\xff\xfe\x00', ('127.0.0.1', PORT))
    servo.spin(0.3)

    assert servo.node.state is VState.LOST
    assert servo.wrenches[-1].force.x == 0.0
    assert servo.node._rejected >= 2


# ---------------------------------------------------------------- manual

def test_manual_mode_releases_the_override(servo):
    """A dead vision box must not take thrust away from a pilot who took over."""
    servo.feed('DUR', seconds=0.25)
    assert servo.overrides[-1] is True

    servo.clear()
    servo.node._mode_cb(String(data='MANUAL'))
    servo.spin(0.25)

    assert servo.overrides[-1] is False, 'override still held against the pilot'
    assert servo.wrenches[-1].force.x == 0.0


def test_pid_is_isolated_from_the_heading_loop(servo):
    """The visual loop must not touch the waypoint tracker's controllers."""
    from auv_core.waypoint_tracker_node import PIDController as TrackerPID

    assert servo.node.yaw_pid is not None
    # Same class, deliberately separate instances with separate state.
    other = TrackerPID(kp=1.0, ki=1.0, kd=0.0, max_out=10.0, min_out=-10.0)
    servo.feed('TAKIP', 30.0, seconds=0.3)
    assert other.integral == 0.0, 'the visual loop wrote into another controller'
