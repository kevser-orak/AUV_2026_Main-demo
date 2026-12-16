#!/usr/bin/env python3
"""
Shared PID implementation for the AUV control stack.

Every loop in the vehicle instantiates its own controller from this module.
Sharing the *code* is not the same as sharing the *state*: each PIDController
owns its integral and derivative history, so the visual-servo yaw loop and the
IMU heading loop never touch each other's memory even though they run the same
maths.

Fixes over the original in-line implementation in waypoint_tracker_node.py:

  1. Real anti-windup. The old code clamped the integral to `max_out / ki`,
     which bounds the integral *contribution* to max_out but keeps integrating
     while the output is already saturated. With kp large enough to saturate on
     its own, the integral still wound to full scale and then had to unwind
     through an equal and opposite error — textbook integrator overshoot. We
     now use conditional integration: while the output is saturated, error that
     pushes *further* into the stop is not accumulated.

  2. ki == 0 no longer accumulates. The old code skipped the clamp entirely
     when ki was zero, so the integral grew without bound. That is invisible
     until someone raises ki at runtime — which these nodes do, every single
     control cycle, from ROS parameters — at which point the accumulated
     garbage is multiplied in and the vehicle lurches.

  3. Both output limits bound the integral, not just max_out. Asymmetric
     limits (max_out=15, min_out=-5) previously allowed the integral to wind
     three times further negative than the controller could ever act on.

  4. dt is sanity-checked. A stalled sensor followed by a resumed one used to
     produce a single enormous dt, which multiplied the integral by that dt and
     divided the derivative by it, producing one huge output spike.

  5. Optional first-order filter on the derivative. Differentiating a noisy
     measurement (a vision angle at 20 Hz especially) multiplies that noise by
     kd/dt. The filter is opt-in so existing tuning is unaffected by default.
"""

from __future__ import annotations

import math


class PIDController:
    """
    A single-loop PID with anti-windup, deadzone and optional angle wrapping.

    Args:
        kp, ki, kd:     gains.
        max_out/min_out: output saturation limits, in the units of the output.
        feed_forward:   added to the output before saturation.
        deadzone:       errors inside +/- deadzone are treated as zero, and the
                        remaining error is shifted rather than stepped, so the
                        response stays continuous at the boundary.
        is_angular:     wrap the error difference used by the derivative into
                        (-pi, pi]. Set this only when the error is in RADIANS.
        max_dt:         any dt above this is treated as a discontinuity: the
                        derivative is skipped and the integral is not advanced.
        d_filter_alpha: 0.0 disables filtering (raw derivative, the historical
                        behaviour). Values in (0, 1) apply
                        d = alpha*d_prev + (1-alpha)*d_raw.
    """

    def __init__(self, kp, ki, kd, max_out, min_out,
                 feed_forward=0.0, deadzone=0.0, is_angular=False,
                 max_dt=0.5, d_filter_alpha=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.min_out = min_out
        self.feed_forward = feed_forward
        self.deadzone = deadzone
        self.is_angular = is_angular
        self.max_dt = max_dt
        self.d_filter_alpha = d_filter_alpha

        self.integral = 0.0
        self.prev_error = 0.0
        self.has_prev = False
        self.saturated = False
        self._d_filtered = 0.0

    # ------------------------------------------------------------------ core

    def _apply_deadzone(self, error: float) -> float:
        if error > self.deadzone:
            return error - self.deadzone
        if error < -self.deadzone:
            return error + self.deadzone
        return 0.0

    def compute(self, error: float, dt: float) -> float:
        # A non-finite error means the sensor feeding us is broken. Command
        # nothing rather than propagating NaN into a thruster.
        if not math.isfinite(error) or not math.isfinite(dt):
            return 0.0

        if dt <= 0.0:
            return 0.0

        # A dt far larger than the loop period means the loop stalled. Advancing
        # the integral by that dt, or dividing the derivative by it, would emit
        # one enormous spike on the first tick after recovery.
        discontinuous = dt > self.max_dt
        if discontinuous:
            self.has_prev = False

        inside_deadzone = abs(error) <= self.deadzone
        error = self._apply_deadzone(error)

        if inside_deadzone:
            # Bleed the integral off inside the deadzone so no residual thrust
            # survives once the vehicle is on target.
            self.integral = 0.0

        # --- Proportional ---
        p = self.kp * error

        # --- Derivative (on the deadzone-applied error, so the deadzone does
        #     not itself show up as a step change) ---
        if self.has_prev and not discontinuous:
            err_diff = error - self.prev_error
            if self.is_angular:
                err_diff = (err_diff + math.pi) % (2.0 * math.pi) - math.pi
            d_raw = self.kd * err_diff / dt
            if 0.0 < self.d_filter_alpha < 1.0:
                self._d_filtered = (self.d_filter_alpha * self._d_filtered
                                    + (1.0 - self.d_filter_alpha) * d_raw)
                d = self._d_filtered
            else:
                d = d_raw
                self._d_filtered = d_raw
        else:
            d = 0.0
            self._d_filtered = 0.0
            self.has_prev = True

        self.prev_error = error

        # --- Integral with conditional anti-windup ---
        # With ki == 0 the integral is meaningless but not harmless: these nodes
        # re-read their gains from ROS parameters every cycle, so an integral
        # accumulated while ki was 0 would be multiplied in the instant someone
        # raised ki. Hold it at zero instead.
        if self.ki == 0.0:
            self.integral = 0.0
            i = 0.0
            unsaturated = p + d + self.feed_forward
        else:
            candidate = self.integral
            if not discontinuous:
                candidate = self.integral + error * dt

            # Bound the integral's own contribution by whichever limit it is
            # driving towards, so asymmetric limits are respected.
            limit_hi = abs(self.max_out) / abs(self.ki)
            limit_lo = -abs(self.min_out) / abs(self.ki)
            candidate = max(limit_lo, min(limit_hi, candidate))

            trial = p + self.ki * candidate + d + self.feed_forward

            # Conditional integration: refuse the update only when the output is
            # already hard against a stop AND this error would push it further.
            if trial > self.max_out and error > 0.0:
                pass                      # keep the old integral
            elif trial < self.min_out and error < 0.0:
                pass                      # keep the old integral
            else:
                self.integral = candidate

            i = self.ki * self.integral
            unsaturated = p + i + d + self.feed_forward

        output = max(self.min_out, min(self.max_out, unsaturated))
        self.saturated = (output != unsaturated)
        return output

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = 0.0
        self.has_prev = False
        self.saturated = False
        self._d_filtered = 0.0
