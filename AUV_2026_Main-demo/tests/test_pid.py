"""
Unit tests for auv_core.pid.PIDController.

Each test names the defect it pins down. The four marked REGRESSION reproduce
bugs that were present in the original inline controller in
waypoint_tracker_node.py and would fail against it.
"""
import math

import pytest

from auv_core.pid import PIDController


def test_proportional_only():
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0, max_out=100.0, min_out=-100.0)
    assert pid.compute(3.0, 0.02) == pytest.approx(6.0)
    assert pid.compute(-3.0, 0.02) == pytest.approx(-6.0)


def test_output_is_clamped_to_limits():
    pid = PIDController(kp=100.0, ki=0.0, kd=0.0, max_out=15.0, min_out=-5.0)
    assert pid.compute(10.0, 0.02) == pytest.approx(15.0)
    assert pid.compute(-10.0, 0.02) == pytest.approx(-5.0)
    assert pid.saturated


def test_deadzone_shifts_rather_than_steps():
    """Inside the deadzone the output is zero; just outside it is continuous."""
    pid = PIDController(kp=1.0, ki=0.0, kd=0.0, max_out=100.0, min_out=-100.0,
                        deadzone=2.0)
    assert pid.compute(1.9, 0.02) == pytest.approx(0.0)
    assert pid.compute(-1.9, 0.02) == pytest.approx(0.0)
    # 2.5 is 0.5 past the edge, so the output is 0.5 * kp, not 2.5 * kp.
    assert pid.compute(2.5, 0.02) == pytest.approx(0.5)


def test_integral_accumulates_and_reset_clears_it():
    pid = PIDController(kp=0.0, ki=1.0, kd=0.0, max_out=100.0, min_out=-100.0)
    pid.compute(1.0, 0.5)
    out = pid.compute(1.0, 0.5)
    assert out == pytest.approx(1.0)     # 0.5 + 0.5 accumulated
    pid.reset()
    assert pid.integral == 0.0
    assert pid.compute(1.0, 0.5) == pytest.approx(0.5)


# ---------------------------------------------------------------- regressions

def test_regression_no_windup_while_saturated():
    """
    REGRESSION: the old controller kept integrating while the output was
    already pinned at max_out, so after a long saturated stretch the integral
    had to unwind through an equal and opposite error before the output could
    come off the stop -- a large, slow overshoot.
    """
    pid = PIDController(kp=10.0, ki=1.0, kd=0.0, max_out=15.0, min_out=-15.0)

    # Drive it hard against the upper limit for 5 seconds.
    for _ in range(250):
        assert pid.compute(5.0, 0.02) == pytest.approx(15.0)

    wound = pid.integral
    # The old code would have reached error*time = 5*5 = 25 here.
    assert wound < 5.0, f'integral wound up to {wound}, anti-windup did not hold'

    # The error reverses: the output must respond promptly, not after unwinding.
    out = pid.compute(-5.0, 0.02)
    assert out < 0.0, f'output {out} did not reverse promptly after saturation'


def test_regression_ki_zero_does_not_accumulate():
    """
    REGRESSION: with ki == 0 the old code skipped its integral clamp entirely,
    so the integral grew without bound. Invisible until someone raised ki at
    runtime -- which these nodes do every control cycle from ROS parameters --
    at which point the accumulated value was multiplied straight in.
    """
    pid = PIDController(kp=1.0, ki=0.0, kd=0.0, max_out=15.0, min_out=-15.0)
    for _ in range(500):
        pid.compute(5.0, 0.02)

    assert pid.integral == 0.0, f'integral grew to {pid.integral} with ki=0'

    # Now a live retune raises ki. The output must not detonate.
    pid.ki = 1.0
    out = pid.compute(5.0, 0.02)
    assert out == pytest.approx(5.0 + 1.0 * 5.0 * 0.02, abs=1e-6)


def test_regression_asymmetric_limits_bound_the_integral():
    """
    REGRESSION: the old integral clamp used max_out only, so with min_out
    smaller in magnitude the integral could wind far past anything the
    controller could ever act on in that direction.
    """
    pid = PIDController(kp=0.0, ki=1.0, kd=0.0, max_out=15.0, min_out=-3.0)
    for _ in range(2000):
        pid.compute(-5.0, 0.02)
    # Bounded by |min_out| / ki == 3.0, not by max_out / ki == 15.0.
    assert pid.integral >= -3.0 - 1e-6, f'integral reached {pid.integral}'


def test_regression_dt_spike_does_not_produce_a_kick():
    """
    REGRESSION: a stalled loop that resumed produced one enormous dt. The old
    code multiplied the integral by it and divided the derivative by it, so the
    first tick after recovery emitted a huge spike.
    """
    pid = PIDController(kp=1.0, ki=1.0, kd=1.0, max_out=100.0, min_out=-100.0,
                        max_dt=0.5)
    for _ in range(10):
        pid.compute(1.0, 0.02)
    steady = pid.compute(1.0, 0.02)

    # The loop stalls for 30 seconds and then resumes.
    spiked = pid.compute(1.0, 30.0)
    assert abs(spiked - steady) < 1.0, (
        f'dt spike moved the output from {steady} to {spiked}')


def test_non_finite_error_commands_nothing():
    pid = PIDController(kp=1.0, ki=1.0, kd=1.0, max_out=100.0, min_out=-100.0)
    assert pid.compute(float('nan'), 0.02) == 0.0
    assert pid.compute(float('inf'), 0.02) == 0.0
    assert pid.compute(1.0, float('nan')) == 0.0
    # State must be untouched by the rejected calls.
    assert pid.integral == 0.0


def test_zero_or_negative_dt_is_ignored():
    pid = PIDController(kp=1.0, ki=1.0, kd=1.0, max_out=100.0, min_out=-100.0)
    assert pid.compute(5.0, 0.0) == 0.0
    assert pid.compute(5.0, -0.01) == 0.0


def test_angular_wrapping_only_applies_to_the_derivative():
    """A heading error crossing +/-pi must not produce a derivative spike."""
    pid = PIDController(kp=0.0, ki=0.0, kd=1.0, max_out=1e6, min_out=-1e6,
                        is_angular=True)
    pid.compute(math.pi - 0.01, 0.02)
    # The error wraps to the other side: the true change is only 0.02 rad.
    out = pid.compute(-math.pi + 0.01, 0.02)
    assert abs(out) == pytest.approx(1.0, abs=0.01)   # 0.02 rad / 0.02 s


def test_derivative_filter_attenuates_noise():
    noisy = PIDController(kp=0.0, ki=0.0, kd=1.0, max_out=1e6, min_out=-1e6,
                          d_filter_alpha=0.0)
    smooth = PIDController(kp=0.0, ki=0.0, kd=1.0, max_out=1e6, min_out=-1e6,
                           d_filter_alpha=0.8)

    swings = [1.0, -1.0] * 20
    raw_peak = smooth_peak = 0.0
    for e in swings:
        raw_peak = max(raw_peak, abs(noisy.compute(e, 0.02)))
        smooth_peak = max(smooth_peak, abs(smooth.compute(e, 0.02)))

    assert smooth_peak < raw_peak, 'the filter did not attenuate anything'


def test_controllers_do_not_share_state():
    """The whole point of the visual loop being 'isolated'."""
    a = PIDController(kp=0.0, ki=1.0, kd=0.0, max_out=100.0, min_out=-100.0)
    b = PIDController(kp=0.0, ki=1.0, kd=0.0, max_out=100.0, min_out=-100.0)
    for _ in range(50):
        a.compute(1.0, 0.02)
    assert a.integral > 0.0
    assert b.integral == 0.0
