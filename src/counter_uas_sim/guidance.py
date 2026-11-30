"""Interceptor guidance: proportional navigation and a pure-pursuit baseline.

The interceptor is a kinematic point mass with hard, documented limits
from ``InterceptorSpec``:

- a maximum speed (the velocity vector is rescaled, never exceeded),
- a maximum acceleration (every guidance command is clamped to it),
- a capture radius: closing to within it counts as an intercept.

It leaves the launcher at a fixed launch speed aimed at the target's
position at launch time. That initial condition abstracts the boost
phase: pure proportional navigation from a standing start commands
almost no acceleration on a collision course (the line-of-sight rate is
near zero), which is exactly why real interceptors are boosted to speed
before the guidance law takes over.

Four guidance laws are provided so they can be compared honestly:

- **Proportional navigation (PN)**: commands acceleration proportional
  to the line-of-sight rotation rate, a = N * Vc * LOS_rate, applied
  perpendicular to the line of sight. PN flies a near-straight
  collision course, which is why real systems use it.
- **Augmented proportional navigation (APN)**: PN plus a feed-forward
  of the target's lateral acceleration, a = N * Vc * LOS_rate +
  (N / 2) * a_target_perp, after Zarchan. Against a target that holds
  a steady turn, the feed-forward cancels the steady LOS rotation the
  turn would otherwise force PN to chase, so the interceptor stops
  lagging the maneuver. The target acceleration is taken from the
  ground-truth model, the same documented simplification as PN's use
  of ground-truth velocity: it stands in for an onboard seeker with
  a target-acceleration estimate.
- **Predictive intercept**: estimates the time to go from the closing
  speed, extrapolates the target to that intercept point (including
  its acceleration), and steers the velocity vector at the predicted
  point instead of at the target's current position. It is the
  simplest form of intercept-point guidance, and it needs no
  line-of-sight rate at all.
- **Pure pursuit**: continuously steers the velocity vector at the
  target's current position. Simple, and visibly worse on crossing
  targets: it curves in behind the target and wastes energy. It is the
  baseline PN has to beat.

``run_intercept`` integrates one engagement against a ground-truth
target model with semi-implicit Euler steps at a fixed dt. The
interceptor also carries an energy budget (``InterceptorSpec.endurance_s``,
default 60 s of guided flight): when the budget is spent the attempt
ends with outcome ``energy_exhausted``. This makes guidance
comparisons price flight time honestly: a law that only wins by
spiraling after the target for two minutes loses when the motor
would have burned out at one.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class InterceptorSpec:
    max_speed_mps: float = 70.0
    max_accel_mps2: float = 40.0
    capture_radius_m: float = 15.0
    navigation_constant: float = 4.0
    launch_speed_mps: float = 55.0
    endurance_s: float = 60.0
    """Energy budget in seconds of guided flight.

    When the budget is spent the attempt ends with outcome
    ``energy_exhausted``; the model does not coast the interceptor
    ballistically after burnout, it scores the attempt as failed. The
    default of 60 s is a placeholder parameter, set it per platform
    from motor or battery data when you have it. Use
    ``float("inf")`` for the old unlimited-endurance behavior.
    """


def _clamp_accel(accel: np.ndarray, spec: InterceptorSpec) -> np.ndarray:
    magnitude = float(np.linalg.norm(accel))
    if magnitude > spec.max_accel_mps2:
        accel = accel * (spec.max_accel_mps2 / magnitude)
    return accel


def pn_acceleration(int_pos, int_vel, tgt_pos, tgt_vel,
                    spec: InterceptorSpec) -> np.ndarray:
    """True proportional navigation acceleration command."""
    r = np.asarray(tgt_pos, dtype=float) - np.asarray(int_pos, dtype=float)
    distance = float(np.linalg.norm(r))
    if distance < 1e-9:
        return np.zeros(2)
    r_hat = r / distance
    v_rel = np.asarray(tgt_vel, dtype=float) - np.asarray(int_vel, dtype=float)
    closing_speed = -float(r_hat @ v_rel)
    los_rate = float(r[0] * v_rel[1] - r[1] * v_rel[0]) / (distance * distance)
    accel_mag = spec.navigation_constant * closing_speed * los_rate
    perpendicular = np.array([-r_hat[1], r_hat[0]])
    return _clamp_accel(accel_mag * perpendicular, spec)


def apn_acceleration(int_pos, int_vel, tgt_pos, tgt_vel, tgt_accel,
                     spec: InterceptorSpec) -> np.ndarray:
    """Augmented proportional navigation acceleration command.

    PN plus a feed-forward of the target acceleration perpendicular
    to the line of sight: a = N * Vc * LOS_rate + (N / 2) * a_t_perp.
    With no target acceleration the second term is zero and this is
    exactly PN. The (N / 2) factor is Zarchan's: it cancels the
    steady line-of-sight rotation a constant target lateral
    acceleration would otherwise impose, so the interceptor does not
    have to keep re-learning the turn.
    """
    r = np.asarray(tgt_pos, dtype=float) - np.asarray(int_pos, dtype=float)
    distance = float(np.linalg.norm(r))
    if distance < 1e-9:
        return np.zeros(2)
    r_hat = r / distance
    v_rel = np.asarray(tgt_vel, dtype=float) - np.asarray(int_vel, dtype=float)
    closing_speed = -float(r_hat @ v_rel)
    los_rate = float(r[0] * v_rel[1] - r[1] * v_rel[0]) / (distance * distance)
    perpendicular = np.array([-r_hat[1], r_hat[0]])
    pn_term = spec.navigation_constant * closing_speed * los_rate
    target_lateral = float(np.asarray(tgt_accel, dtype=float) @ perpendicular)
    apn_term = 0.5 * spec.navigation_constant * target_lateral
    return _clamp_accel((pn_term + apn_term) * perpendicular, spec)


def predictive_acceleration(int_pos, int_vel, tgt_pos, tgt_vel, tgt_accel,
                            spec: InterceptorSpec,
                            time_constant_s: float = 1.0) -> np.ndarray:
    """Predictive intercept: steer at the extrapolated intercept point.

    The time to go is estimated as range over closing speed, the
    target is extrapolated to that time (including its acceleration),
    and the interceptor steers its velocity vector at the predicted
    point at maximum speed, with a first-order lag of
    ``time_constant_s``. When the closing speed is near zero or
    negative there is no meaningful time to go, so the horizon falls
    back to range over the interceptor's own maximum speed, which
    keeps the law steering at a point ahead of the target rather
    than at its current position.
    """
    r = np.asarray(tgt_pos, dtype=float) - np.asarray(int_pos, dtype=float)
    distance = float(np.linalg.norm(r))
    if distance < 1e-9:
        return np.zeros(2)
    r_hat = r / distance
    v_rel = np.asarray(tgt_vel, dtype=float) - np.asarray(int_vel, dtype=float)
    closing_speed = -float(r_hat @ v_rel)
    if closing_speed > 1.0:
        time_to_go = distance / closing_speed
    else:
        time_to_go = distance / max(spec.max_speed_mps, 1.0)
    time_to_go = min(max(time_to_go, 0.0), 60.0)
    predicted = (np.asarray(tgt_pos, dtype=float)
                 + np.asarray(tgt_vel, dtype=float) * time_to_go
                 + 0.5 * np.asarray(tgt_accel, dtype=float) * time_to_go ** 2)
    to_predicted = predicted - np.asarray(int_pos, dtype=float)
    predicted_distance = float(np.linalg.norm(to_predicted))
    if predicted_distance < 1e-9:
        return np.zeros(2)
    desired_vel = spec.max_speed_mps * (to_predicted / predicted_distance)
    accel = (desired_vel - np.asarray(int_vel, dtype=float)) / time_constant_s
    return _clamp_accel(accel, spec)


def pure_pursuit_acceleration(int_pos, int_vel, tgt_pos,
                              spec: InterceptorSpec) -> np.ndarray:
    """Pure pursuit: steer the velocity vector at the target."""
    r = np.asarray(tgt_pos, dtype=float) - np.asarray(int_pos, dtype=float)
    distance = float(np.linalg.norm(r))
    if distance < 1e-9:
        return np.zeros(2)
    desired = r / distance
    int_vel = np.asarray(int_vel, dtype=float)
    speed = float(np.linalg.norm(int_vel))
    if speed < 1e-6:
        return _clamp_accel(spec.max_accel_mps2 * desired, spec)
    heading = int_vel / speed
    steer = desired - heading * float(desired @ heading)
    steer_norm = float(np.linalg.norm(steer))
    if steer_norm < 1e-9:
        return np.zeros(2)
    gain = min(1.0, 2.0 * steer_norm)
    return _clamp_accel(spec.max_accel_mps2 * gain * (steer / steer_norm), spec)


@dataclass
class InterceptResult:
    intercepted: bool
    miss_distance_m: float
    intercept_time_s: float | None
    flight_time_s: float
    max_speed_mps: float
    outcome: str


def run_intercept(target, launch_position, t_start: float,
                  spec: InterceptorSpec, guidance: str = "pn",
                  dt: float = 0.02, max_duration_s: float = 180.0,
                  perimeter_radius_m: float | None = None,
                  protected_point=(0.0, 0.0)) -> InterceptResult:
    """Simulate one interceptor flyout against a ground-truth target.

    The interceptor leaves the launch position at the spec's launch
    speed, aimed at the target's position at ``t_start``. Integration
    stops on intercept, on the target crossing the protected perimeter
    (when a perimeter is given), when the energy budget
    (``spec.endurance_s``) is spent, or at ``max_duration_s``.
    """
    pos = np.asarray(launch_position, dtype=float).copy()
    protected = np.asarray(protected_point, dtype=float)
    t = float(t_start)
    accel_fn = getattr(target, "acceleration_at", None)

    def target_accel(time: float) -> np.ndarray:
        if accel_fn is None:
            return np.zeros(2)
        return np.asarray(accel_fn(time), dtype=float)
    initial_target = target.position_at(t)
    to_target = initial_target - pos
    distance0 = float(np.linalg.norm(to_target))
    if distance0 > 1e-9:
        vel = spec.launch_speed_mps * (to_target / distance0)
    else:
        vel = np.zeros(2)
    min_range = float("inf")
    max_speed = float(np.linalg.norm(vel))
    steps = int(max_duration_s / dt)

    for _ in range(steps + 1):
        tgt_pos = target.position_at(t)
        tgt_vel = target.velocity_at(t)
        separation = float(np.linalg.norm(tgt_pos - pos))
        min_range = min(min_range, separation)
        if separation <= spec.capture_radius_m:
            return InterceptResult(True, separation, t, t - t_start,
                                   max_speed, "intercept")
        if perimeter_radius_m is not None:
            if float(np.linalg.norm(tgt_pos - protected)) <= perimeter_radius_m:
                return InterceptResult(False, min_range, None, t - t_start,
                                       max_speed, "target_reached_perimeter")
        if t - t_start >= spec.endurance_s:
            return InterceptResult(False, min_range, None, t - t_start,
                                   max_speed, "energy_exhausted")
        if guidance == "pn":
            accel = pn_acceleration(pos, vel, tgt_pos, tgt_vel, spec)
        elif guidance == "apn":
            accel = apn_acceleration(pos, vel, tgt_pos, tgt_vel,
                                     target_accel(t), spec)
        elif guidance == "predictive":
            accel = predictive_acceleration(pos, vel, tgt_pos, tgt_vel,
                                            target_accel(t), spec)
        elif guidance == "pure_pursuit":
            accel = pure_pursuit_acceleration(pos, vel, tgt_pos, spec)
        else:
            raise ValueError(f"unknown guidance law: {guidance!r}")
        vel = vel + accel * dt
        speed = float(np.linalg.norm(vel))
        if speed > spec.max_speed_mps:
            vel = vel * (spec.max_speed_mps / speed)
            speed = spec.max_speed_mps
        max_speed = max(max_speed, speed)
        pos = pos + vel * dt
        t += dt

    return InterceptResult(False, min_range, None, t - t_start,
                           max_speed, "timeout")
