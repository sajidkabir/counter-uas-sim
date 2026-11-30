"""Augmented PN and predictive intercept guidance.

The maneuvering weakness documented in the README (PN 2 of 41
maneuvering intercepts at the seed-42 reference, under the 60 s
energy budget) is the target. The numbers below were measured from
the implementation, not chosen: a 0.07 rad/s turning intruder
launched on from 3,060 m out is the case where PN fails and the new
laws are measured against it.
"""

import numpy as np

from counter_uas_sim.guidance import InterceptorSpec, run_intercept
from counter_uas_sim.targets import (
    ConstantVelocityTarget,
    DivingTarget,
    ManeuveringTarget,
)


def _turning_target(turn_rate=0.07):
    return ManeuveringTarget((-3000.0, 600.0), (38.0, -6.0), turn_rate)


def test_apn_reduces_to_pn_without_target_acceleration():
    # A constant-velocity target has zero acceleration, so the APN
    # feed-forward term is zero and the two laws must agree exactly.
    target = ConstantVelocityTarget((-2500.0, 300.0), (35.0, -4.0))
    spec = InterceptorSpec()
    pn = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance="pn")
    apn = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance="apn")
    assert pn.intercepted and apn.intercepted
    assert apn.miss_distance_m == pn.miss_distance_m
    assert apn.flight_time_s == pn.flight_time_s


def test_predictive_intercepts_turning_target_inside_the_budget():
    # 0.07 rad/s turn, 60 s budget: PN ends at energy exhaustion
    # 654 m away, predictive intercepts at 14 m in 51 s.
    target = _turning_target()
    spec = InterceptorSpec()
    pn = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance="pn")
    assert not pn.intercepted
    assert pn.outcome == "energy_exhausted"
    assert pn.miss_distance_m > 500.0
    predictive = run_intercept(target, (0.0, 0.0), 0.0, spec,
                               guidance="predictive")
    assert predictive.intercepted
    assert predictive.miss_distance_m <= spec.capture_radius_m
    assert predictive.flight_time_s < spec.endurance_s


def test_apn_intercepts_turning_target_given_time():
    # With the budget lifted, PN still never intercepts this target
    # (654 m miss at the 180 s timeout) while APN's feed-forward
    # closes it in 78 s. APN fixes the guidance failure; the 60 s
    # budget is what still blocks it in the reference Monte Carlo.
    target = _turning_target()
    spec = InterceptorSpec(endurance_s=float("inf"))
    pn = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance="pn")
    assert not pn.intercepted
    assert pn.miss_distance_m > 500.0
    apn = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance="apn")
    assert apn.intercepted
    assert apn.miss_distance_m <= spec.capture_radius_m


def test_predictive_is_fastest_on_a_short_range_turning_target():
    # Launched from 1,190 m out against a hard 0.10 rad/s turn, all
    # laws intercept, but predictive's intercept-point steering gets
    # there first (14 s vs PN's 17 s).
    target = ManeuveringTarget((-1100.0, 450.0), (38.0, -6.0), 0.10)
    spec = InterceptorSpec()
    pn = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance="pn")
    predictive = run_intercept(target, (0.0, 0.0), 0.0, spec,
                               guidance="predictive")
    assert pn.intercepted and predictive.intercepted
    assert predictive.flight_time_s < pn.flight_time_s


def test_all_four_laws_respect_the_speed_limit():
    target = _turning_target()
    spec = InterceptorSpec()
    for law in ("pn", "apn", "predictive", "pure_pursuit"):
        result = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance=law)
        assert result.max_speed_mps <= spec.max_speed_mps + 1e-9


def test_unknown_guidance_law_is_rejected():
    target = ConstantVelocityTarget((-2500.0, 300.0), (35.0, -4.0))
    spec = InterceptorSpec()
    try:
        run_intercept(target, (0.0, 0.0), 0.0, spec, guidance="bogus")
    except ValueError as exc:
        assert "bogus" in str(exc)
    else:
        raise AssertionError("expected ValueError for unknown guidance")


def test_targets_without_acceleration_still_fly():
    # Backward compatibility: a user target class that only defines
    # position_at / velocity_at must still work under every law; the
    # new laws treat its acceleration as zero.
    class SimpleTarget:
        def position_at(self, t):
            return np.array([-2500.0 + 35.0 * t, 300.0 - 4.0 * t])

        def velocity_at(self, t):
            return np.array([35.0, -4.0])

    target = SimpleTarget()
    spec = InterceptorSpec()
    for law in ("pn", "apn", "predictive", "pure_pursuit"):
        result = run_intercept(target, (0.0, 0.0), 0.0, spec, guidance=law)
        assert result.intercepted


def test_predictive_handles_a_target_flying_away():
    # Closing speed at or below zero: the law must fall back to a
    # sane horizon and return a result, not raise or loop forever.
    target = ConstantVelocityTarget((-2500.0, 300.0), (-45.0, 0.0))
    spec = InterceptorSpec()
    result = run_intercept(target, (0.0, 0.0), 0.0, spec,
                           guidance="predictive")
    assert not result.intercepted
    assert result.outcome in ("energy_exhausted", "timeout")


def test_maneuvering_target_acceleration_is_centripetal():
    # 38 m/s at 0.07 rad/s: |a| = 2.66 m/s2, perpendicular to the
    # velocity, pointing toward the centre of the turn.
    target = ManeuveringTarget((-3000.0, 600.0), (38.0, -6.0), 0.07)
    accel = target.acceleration_at(0.0)
    speed = float(np.linalg.norm(target.velocity_at(0.0)))
    assert abs(float(np.linalg.norm(accel)) - speed * 0.07) < 1e-9
    assert abs(float(accel @ target.velocity_at(0.0))) < 1e-9
    # At t = 0 the velocity is (38, -6), so a = 0.07 * (6, 38).
    assert np.allclose(accel, [0.42, 2.66])


def test_diving_target_acceleration_is_constant():
    target = DivingTarget((0.0, 0.0), (30.0, 0.0), (2.0, -1.0))
    assert np.allclose(target.acceleration_at(0.0), [2.0, -1.0])
    assert np.allclose(target.acceleration_at(25.0), [2.0, -1.0])


def test_constant_velocity_target_acceleration_is_zero():
    target = ConstantVelocityTarget((0.0, 0.0), (30.0, 0.0))
    assert np.allclose(target.acceleration_at(10.0), [0.0, 0.0])
