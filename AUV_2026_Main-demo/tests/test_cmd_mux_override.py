"""
Integration tests for the command mux's visual override.

The override exists because zeroing the visual wrench is not enough on its own:
the waypoint tracker keeps publishing a perfectly valid /control/wrench_auto
the whole time, and something has to throw that away. These tests assert on
/control/wrench — the single topic the thruster allocator actually consumes.
"""
import time

import pytest
from geometry_msgs.msg import Wrench
from std_msgs.msg import Bool, String

from auv_core.cmd_mux_node import CmdMuxNode


class Harness:
    def __init__(self, rclpy, **overrides):
        from rclpy.parameter import Parameter

        params = {
            'publish_rate_hz': 50.0,
            'auto_timeout_sec': 1.0,
            'visual_timeout_sec': 0.3,
            'override_timeout_sec': 0.3,
            'initial_mode': 'AUTO',
        }
        params.update(overrides)

        self.rclpy = rclpy
        self.node = CmdMuxNode()
        self.node.set_parameters([Parameter(k, value=v) for k, v in params.items()])

        self.out = []
        self.armed = []
        self.source = []

        self.sink = rclpy.create_node('cmd_mux_test_sink')
        self.sink.create_subscription(Wrench, '/control/wrench',
                                      lambda m: self.out.append(m), 10)
        self.sink.create_subscription(Bool, '/control/arm',
                                      lambda m: self.armed.append(m.data), 10)
        self.sink.create_subscription(String, '/control/active_source',
                                      lambda m: self.source.append(m.data), 10)

    def auto(self, fx=0.0, tz=0.0):
        w = Wrench()
        w.force.x = fx
        w.torque.z = tz
        self.node._auto_cb(w)
        self.node._auto_arm_cb(Bool(data=True))

    def visual(self, fx=0.0, tz=0.0):
        w = Wrench()
        w.force.x = fx
        w.torque.z = tz
        self.node._visual_cb(w)
        self.node._visual_arm_cb(Bool(data=True))

    def override(self, value):
        self.node._override_cb(Bool(data=value))

    def spin(self, seconds=0.2):
        end = time.time() + seconds
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.005)
            self.rclpy.spin_once(self.sink, timeout_sec=0.005)

    def clear(self):
        self.out.clear()
        self.armed.clear()
        self.source.clear()

    def close(self):
        self.node.destroy_node()
        self.sink.destroy_node()


@pytest.fixture
def mux(ros):
    h = Harness(ros)
    yield h
    h.close()


def test_auto_passes_through_without_an_override(mux):
    mux.auto(fx=12.0)
    mux.spin(0.2)
    assert mux.out[-1].force.x == pytest.approx(12.0)
    assert mux.source[-1] == 'AUTO'


def test_override_discards_the_autonomous_wrench(mux):
    """The point of the whole mechanism."""
    mux.auto(fx=12.0, tz=3.0)
    mux.spin(0.15)
    assert mux.out[-1].force.x == pytest.approx(12.0)

    mux.clear()
    mux.override(True)
    # The waypoint tracker keeps right on publishing.
    for _ in range(10):
        mux.auto(fx=12.0, tz=3.0)
        mux.spin(0.02)

    last = mux.out[-1]
    assert last.force.x == 0.0, 'autonomous wrench survived the override'
    assert last.torque.z == 0.0
    assert mux.armed[-1] is False, 'still armed under an override'
    assert mux.source[-1] == 'VISUAL_OVERRIDE'


def test_override_release_restores_control(mux):
    mux.override(True)
    mux.auto(fx=12.0)
    mux.spin(0.15)
    assert mux.out[-1].force.x == 0.0

    mux.clear()
    mux.override(False)
    mux.auto(fx=12.0)
    mux.spin(0.15)
    assert mux.out[-1].force.x == pytest.approx(12.0)


def test_a_dead_visual_servo_fails_closed(mux):
    """
    If the visual servo crashes while holding the stop, the stop must stay on.
    A latch that releases itself when its owner dies is not a safety feature.
    """
    mux.override(True)
    mux.auto(fx=12.0)
    mux.spin(0.15)
    assert mux.out[-1].force.x == 0.0

    # The servo dies: no more /control/visual_override messages at all.
    mux.clear()
    for _ in range(20):
        mux.auto(fx=12.0)
        mux.spin(0.03)

    assert mux.out[-1].force.x == 0.0, 'stop released when its publisher died'
    assert mux.source[-1] == 'VISUAL_OVERRIDE'


def test_a_servo_that_never_ran_does_not_block_the_vehicle(mux):
    """The converse: no visual servo in the launch must not mean no thrust."""
    mux.auto(fx=12.0)
    mux.spin(0.4)
    assert mux.out[-1].force.x == pytest.approx(12.0)
    assert mux.source[-1] == 'AUTO'


def test_manual_is_exempt_from_the_override(mux):
    """A pilot who has taken over must not lose thrust to a dead vision box."""
    mux.override(True)
    mux.node._mode_cb(String(data='MANUAL'))

    w = Wrench()
    w.force.x = 9.0
    for _ in range(10):
        mux.node._manual_cb(w)
        mux.node._manual_arm_cb(Bool(data=True))
        mux.spin(0.02)

    assert mux.out[-1].force.x == pytest.approx(9.0), 'pilot lost thrust to the override'
    assert mux.source[-1] == 'MANUAL'


def test_estop_still_outranks_everything(mux):
    mux.node._mode_cb(String(data='MANUAL'))
    mux.node._estop_cb(Bool(data=True))
    w = Wrench()
    w.force.x = 9.0
    for _ in range(5):
        mux.node._manual_cb(w)
        mux.spin(0.02)

    assert mux.out[-1].force.x == 0.0
    assert mux.source[-1] == 'ESTOP'


def test_visual_mode_passes_the_visual_wrench(mux):
    mux.node._mode_cb(String(data='VISUAL'))
    mux.override(False)
    for _ in range(6):
        mux.visual(fx=8.0, tz=-2.0)
        mux.spin(0.02)

    assert mux.out[-1].force.x == pytest.approx(8.0)
    assert mux.out[-1].torque.z == pytest.approx(-2.0)
    assert mux.source[-1] == 'VISUAL'


def test_visual_mode_zeroes_when_the_servo_goes_quiet(mux):
    mux.node._mode_cb(String(data='VISUAL'))
    mux.override(False)
    mux.visual(fx=8.0)
    mux.spin(0.1)
    assert mux.out[-1].force.x == pytest.approx(8.0)

    mux.clear()
    mux.spin(0.5)     # silence past visual_timeout_sec
    assert mux.out[-1].force.x == 0.0
    assert mux.armed[-1] is False
