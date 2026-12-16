"""
End-to-end test: synthetic pool footage -> detector -> UDP -> visual servo.

Builds video frames containing a red track on a blue-green floor, pushes them
through the real UnderwaterTrackDetector, and asserts the two outputs the
flight controller depends on. Then it feeds those same outputs to the real
visual servo node and checks the vehicle would move the right way.

This is the test that would have caught a sign error before the pool session.
"""
import os
import socket
import sys
import time

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, 'opencv_line_detection'))

from opencv_last import UnderwaterTrackDetector          # noqa: E402
from auv_core import vision_telemetry as vt              # noqa: E402


W, H = 640, 480
FLOOR = (110, 90, 40)      # BGR, a murky blue-green pool floor
TRACK = (40, 40, 210)      # BGR red stripe


def make_frame(angle_deg=0.0, length_frac=1.0, present=True):
    """
    A red stripe running up from the bottom-centre of the lower half.

    angle_deg > 0 leans the stripe to the RIGHT of the nose, which is what the
    detector should report as a positive path_angle.
    """
    frame = np.dstack([np.full((H, W), c, np.uint8) for c in FLOOR])

    if not present:
        return frame

    roi_top = int(H * 0.50)
    base = (W // 2, H - 5)
    span = int((H - roi_top) * length_frac)
    theta = np.radians(angle_deg)
    tip = (int(base[0] + span * np.sin(theta)),
           int(base[1] - span * np.cos(theta)))
    cv2.line(frame, base, tip, TRACK, 46)
    return frame


def make_end_of_track_frame():
    """
    The last stub of track, sitting entirely below the detector's decision line.

    The detector calls end-of-track when the stripe's topmost pixel is below
    80% of the ROI height AND there is essentially no red above that line. With
    a 480px frame the ROI starts at y=240, so the decision line is at y=432:
    this patch runs from y=445 to y=478 and clears it with room to spare.
    """
    frame = np.dstack([np.full((H, W), c, np.uint8) for c in FLOOR])
    cv2.rectangle(frame, (300, 445), (340, 478), TRACK, -1)
    return frame


def run_detector(frames, **kwargs):
    det = UnderwaterTrackDetector(**kwargs)
    out = []
    for f in frames:
        mask, roi_top = det.detect_red_track(f)
        decision, pts = det.evaluate_decision(mask, roi_top)
        angle = float(pts[6]) if pts and len(pts) >= 7 else None
        out.append((decision, angle))
    return det, out


# ------------------------------------------------------------------ detector

def test_detector_finds_a_centred_track():
    _, results = run_detector([make_frame(0.0)] * 10)
    decisions = [d for d, _ in results]
    angles = [a for _, a in results if a is not None]

    assert 'TAKIP' in decisions, f'never reported TAKIP: {set(decisions)}'
    assert angles, 'never produced a path angle'
    assert abs(angles[-1]) < 8.0, f'centred track reported as {angles[-1]:.1f} deg'


def test_track_leaning_right_gives_a_positive_angle():
    _, results = run_detector([make_frame(25.0)] * 10)
    angles = [a for _, a in results if a is not None]
    assert angles, 'no angle produced'
    assert angles[-1] > 3.0, (
        f'track leaning right reported {angles[-1]:.1f} deg, expected positive')


def test_track_leaning_left_gives_a_negative_angle():
    _, results = run_detector([make_frame(-25.0)] * 10)
    angles = [a for _, a in results if a is not None]
    assert angles, 'no angle produced'
    assert angles[-1] < -3.0, (
        f'track leaning left reported {angles[-1]:.1f} deg, expected negative')


def test_angle_grows_with_the_lean():
    """Monotonicity matters more than absolute calibration for a P controller."""
    seen = []
    for lean in (0.0, 10.0, 20.0, 30.0):
        _, results = run_detector([make_frame(lean)] * 8)
        angles = [a for _, a in results if a is not None]
        assert angles, f'no angle at lean {lean}'
        seen.append(angles[-1])

    for earlier, later in zip(seen, seen[1:]):
        assert later > earlier - 1.0, f'angle did not grow: {seen}'


def test_empty_floor_reports_no_track():
    _, results = run_detector([make_frame(present=False)] * 10)
    decisions = {d for d, _ in results}
    angles = [a for _, a in results if a is not None]
    assert angles == [], 'invented a path angle with no track in frame'
    assert 'PARKUR BULUNAMADI' in decisions


def test_short_stub_of_track_eventually_reports_dur():
    """The end-of-track condition: stripe only below the decision line."""
    frames = [make_end_of_track_frame()] * 40
    _, results = run_detector(frames, confirm_threshold=4, end_of_track_frames=10)
    decisions = [d for d, _ in results]
    assert 'DUR' in decisions, f'end of track never latched: {set(decisions)}'


def test_dur_needs_sustained_evidence():
    """A single end-of-track frame must not stop the vehicle — it takes 10."""
    frames = [make_frame(0.0)] * 5 + [make_end_of_track_frame()] * 3
    _, results = run_detector(frames, confirm_threshold=4, end_of_track_frames=10)
    assert results[-1][0] != 'DUR', 'DUR latched on only 3 frames of evidence'


# ------------------------------------------------- detector -> servo, live

def test_full_pipeline_steers_the_right_way(ros):
    """
    The whole chain, for real: frames -> detector -> UDP -> node -> wrench.

    A track leaning right must end up as a negative (starboard) yaw torque and
    a positive surge.
    """
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Wrench
    from auv_core.visual_servo_node import VisualServoNode, VState

    port = 19207
    node = VisualServoNode()
    node.set_parameters([
        Parameter('vision_timeout_sec', value=0.5),
        Parameter('surge_force_n', value=8.0),
        Parameter('pid_visual_yaw_kp', value=0.25),
        Parameter('pid_visual_yaw_ki', value=0.0),
        Parameter('pid_visual_yaw_kd', value=0.0),
        Parameter('state_log_period_sec', value=0.0),
    ])
    node._sock.close()
    node._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    node._sock.setblocking(False)
    node._sock.bind(('127.0.0.1', port))

    received = []
    sink = ros.create_node('e2e_sink')
    sink.create_subscription(Wrench, '/control/wrench_visual',
                             lambda m: received.append(m), 10)

    pub = vt.VisionPublisher('127.0.0.1', port)
    det = UnderwaterTrackDetector()

    try:
        for _ in range(15):
            frame = make_frame(25.0)
            mask, roi_top = det.detect_red_track(frame)
            decision, pts = det.evaluate_decision(mask, roi_top)
            valid = bool(pts) and len(pts) >= 7
            pub.send(decision, float(pts[6]) if valid else 0.0, valid)

            end = time.time() + 0.03
            while time.time() < end:
                ros.spin_once(node, timeout_sec=0.005)
                ros.spin_once(sink, timeout_sec=0.005)

        assert node.state is VState.TRACKING, f'ended in {node.state}'
        assert received, 'no wrench published'
        last = received[-1]
        assert last.force.x == pytest.approx(8.0), 'no forward surge'
        assert last.torque.z < 0.0, (
            f'track to starboard produced torque {last.torque.z:+.3f}, '
            f'expected negative (yaw right)')
    finally:
        pub.close()
        node.destroy_node()
        sink.destroy_node()


def test_pipeline_stops_on_end_of_track(ros):
    """DUR from the real detector must zero every output."""
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Wrench
    from std_msgs.msg import Bool
    from auv_core.visual_servo_node import VisualServoNode, VState

    port = 19208
    node = VisualServoNode()
    node.set_parameters([
        Parameter('vision_timeout_sec', value=0.5),
        Parameter('state_log_period_sec', value=0.0),
    ])
    node._sock.close()
    node._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    node._sock.setblocking(False)
    node._sock.bind(('127.0.0.1', port))

    wrenches, overrides = [], []
    sink = ros.create_node('e2e_stop_sink')
    sink.create_subscription(Wrench, '/control/wrench_visual',
                             lambda m: wrenches.append(m), 10)
    sink.create_subscription(Bool, '/control/visual_override',
                             lambda m: overrides.append(m.data), 10)

    pub = vt.VisionPublisher('127.0.0.1', port)
    det = UnderwaterTrackDetector(confirm_threshold=4, end_of_track_frames=10)

    try:
        # Long track first, then a stub that trips end-of-track.
        sequence = [make_frame(0.0, 1.0)] * 8 + [make_end_of_track_frame()] * 40
        for frame in sequence:
            mask, roi_top = det.detect_red_track(frame)
            decision, pts = det.evaluate_decision(mask, roi_top)
            valid = bool(pts) and len(pts) >= 7
            pub.send(decision, float(pts[6]) if valid else 0.0, valid)

            end = time.time() + 0.015
            while time.time() < end:
                ros.spin_once(node, timeout_sec=0.003)
                ros.spin_once(sink, timeout_sec=0.003)

        assert node.state is VState.STOPPED, f'ended in {node.state}, expected STOPPED'
        last = wrenches[-1]
        assert (last.force.x, last.force.y, last.force.z) == (0.0, 0.0, 0.0)
        assert (last.torque.x, last.torque.y, last.torque.z) == (0.0, 0.0, 0.0)
        assert overrides[-1] is True
    finally:
        pub.close()
        node.destroy_node()
        sink.destroy_node()
