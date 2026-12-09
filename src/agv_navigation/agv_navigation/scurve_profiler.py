"""Pure-Python 3rd-order discrete S-curve (jerk-limited) velocity profiler.

Implements a phase-plane discrete S-curve filter with asymmetric
acceleration/deceleration limits, zero-crossing guard, and immediate
emergency bypass reset for differential-drive velocity smoothing.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple


@dataclass
class SCurveAxisState:
    """Mutable state of a single 1D velocity axis.

    Attributes:
        pos_v: Current filtered velocity (m/s or rad/s).
        acc: Current filtered acceleration (m/s^2 or rad/s^2).
    """

    pos_v: float = 0.0
    acc: float = 0.0


@dataclass
class SCurveLimits:
    """Kinematic bounds for a single velocity axis.

    Attributes:
        v_min: Minimum allowed velocity (e.g. negative reverse bound).
        v_max: Maximum allowed velocity.
        accel_max: Maximum acceleration magnitude when speeding up (>= 0).
        decel_max: Maximum deceleration magnitude when braking toward zero (>= 0).
        jerk_max: Maximum jerk magnitude (rate of change of acceleration, >= 0).
    """

    v_min: float
    v_max: float
    accel_max: float
    decel_max: float
    jerk_max: float


def _clip(value: float, low: float, high: float) -> float:
    """Clamp ``value`` into the inclusive range ``[low, high]``."""
    if value < low:
        return low
    if value > high:
        return high
    return value


def step_scurve_axis(
    state: SCurveAxisState,
    v_ref: float,
    dt: float,
    limits: SCurveLimits,
    bypass: bool = False,
) -> float:
    """Advance a single velocity axis by one discrete S-curve step.

    Applies the discrete 3rd-order phase-plane law:
      1. If ``bypass`` is True (or ``v_ref`` is non-finite), immediately reset
         ``state`` to ``(0.0, 0.0)`` and return ``0.0``.
      2. Clamp ``v_ref`` to ``[v_min, v_max]`` and compute ``e_v = v_ref - v``.
      3. Select ``a_lim = decel_max`` when decelerating toward zero
         (``v * e_v < 0``) and ``accel_max`` otherwise.
      4. Snap to ``(v_ref, 0.0)`` when within the discrete stopping deadband
         ``|e_v| <= max(1e-4, 0.5 * j_max * dt^2)`` and ``|a| <= j_max * dt``.
      5. Otherwise compute the phase-plane target acceleration
         ``a_curve = copysign(min(a_lim, (-j_max*dt + sqrt((j_max*dt)^2 + 8*j_max*|e_v|)) / 2), e_v)``,
         slew ``a`` by at most ``+-j_max * dt``, clip to ``[a_lo, a_hi]``,
         integrate ``v' = clip(v + a' * dt, v_min, v_max)``, and apply the
         zero-crossing guard ``|v_ref| < 1e-4 and v * v' <= 0 -> (0.0, 0.0)``.

    Args:
        state: Mutable ``SCurveAxisState`` updated in place.
        v_ref: Desired target velocity.
        dt: Discrete timestep in seconds.
        limits: Axis velocity, acceleration, deceleration, and jerk bounds.
        bypass: When True, immediately resets state to zero and returns ``0.0``.

    Returns:
        The updated velocity ``state.pos_v``.
    """
    if bypass or not math.isfinite(v_ref):
        state.pos_v = 0.0
        state.acc = 0.0
        return 0.0

    v_min = float(limits.v_min)
    v_max = float(limits.v_max)
    if v_min > v_max:
        v_min, v_max = v_max, v_min

    if not math.isfinite(dt) or dt <= 0.0:
        state.pos_v = _clip(float(state.pos_v), v_min, v_max)
        return state.pos_v

    accel_max = max(0.0, float(limits.accel_max))
    decel_max = max(0.0, float(limits.decel_max))
    j_max = max(0.0, float(limits.jerk_max))

    v = float(state.pos_v)
    a = float(state.acc)
    v_target = _clip(float(v_ref), v_min, v_max)
    e_v = v_target - v

    # Decelerating toward zero iff velocity and velocity error have opposite signs.
    decelerating = (v > 0.0 and e_v < 0.0) or (v < 0.0 and e_v > 0.0)
    a_lim = decel_max if decelerating else accel_max

    snap_vel_tol = max(1e-4, 0.5 * j_max * dt * dt)
    snap_acc_tol = j_max * dt
    if abs(e_v) <= snap_vel_tol and abs(a) <= snap_acc_tol:
        state.pos_v = v_target
        state.acc = 0.0
        return state.pos_v

    if e_v == 0.0:
        a_curve = 0.0
    else:
        j_dt = j_max * dt
        disc = j_dt * j_dt + 8.0 * j_max * abs(e_v)
        a_mag = min(a_lim, 0.5 * (-j_dt + math.sqrt(disc)))
        a_curve = math.copysign(a_mag, e_v)

    da_max = j_max * dt
    a_slewed = a + _clip(a_curve - a, -da_max, da_max)

    if v > 0.0:
        a_lo, a_hi = -decel_max, accel_max
    elif v < 0.0:
        a_lo, a_hi = -accel_max, decel_max
    else:
        a_lo, a_hi = -accel_max, accel_max

    a_next = _clip(a_slewed, a_lo, a_hi)
    v_next = _clip(v + a_next * dt, v_min, v_max)

    if abs(v_target) < 1e-4 and (v * v_next <= 0.0):
        state.pos_v = 0.0
        state.acc = 0.0
        return 0.0

    state.pos_v = v_next
    state.acc = a_next
    return state.pos_v


class DifferentialSCurveFilter:
    """Dual-axis S-curve velocity filter for differential-drive robots.

    Smooths linear (``v``) and angular (``w``) velocity commands independently
    using ``step_scurve_axis``.
    """

    def __init__(self, v_limits: SCurveLimits, w_limits: SCurveLimits) -> None:
        """Initialize the filter with linear and angular kinematic limits."""
        self.v_limits = v_limits
        self.w_limits = w_limits
        self.v_state = SCurveAxisState()
        self.w_state = SCurveAxisState()

    def step(
        self,
        v_ref: float,
        w_ref: float,
        dt: float,
        bypass: bool = False,
    ) -> Tuple[float, float]:
        """Advance both linear and angular S-curve axes by ``dt`` seconds.

        Args:
            v_ref: Target linear velocity (m/s).
            w_ref: Target angular velocity (rad/s).
            dt: Discrete timestep in seconds.
            bypass: When True, immediately resets both axes to zero.

        Returns:
            Tuple ``(v_out, w_out)`` of smoothed velocities.
        """
        v_out = step_scurve_axis(self.v_state, v_ref, dt, self.v_limits, bypass=bypass)
        w_out = step_scurve_axis(self.w_state, w_ref, dt, self.w_limits, bypass=bypass)
        return (v_out, w_out)

    def update_limits(
        self,
        v_limits: Optional[SCurveLimits] = None,
        w_limits: Optional[SCurveLimits] = None,
    ) -> None:
        """Update linear and/or angular kinematic limits in place."""
        if v_limits is not None:
            self.v_limits = v_limits
        if w_limits is not None:
            self.w_limits = w_limits

    def reset(self, v: float = 0.0, w: float = 0.0) -> None:
        """Reset both axes to the specified velocities with zero acceleration."""
        self.v_state.pos_v = float(v)
        self.v_state.acc = 0.0
        self.w_state.pos_v = float(w)
        self.w_state.acc = 0.0
