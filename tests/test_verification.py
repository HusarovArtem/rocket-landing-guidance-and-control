import numpy as np
import pytest

from rocket_landing.params import VehicleParams
from rocket_landing.verification import (
    reconstruct_thrust,
    reconstruct_tilt_rates,
    audit_trajectory,
    total_violations,
)


def _state(x=0.0, y=0.0, z=0.0, vx=0.0, vy=0.0, vz=0.0, m=25000.0, alpha=0.0, beta=0.0):
    return [x, y, z, vx, vy, vz, m, alpha, beta]


def test_clean_trajectory_has_zero_violations():
    """
    Mass drops at a legal constant rate (a thrust of exactly
    hover-ish size, well inside bounds), tilt stays at 0 throughout,
    z decreases to exactly 0 only at the final step - nothing here
    should trip any check.
    """
    p = VehicleParams()
    dt = 0.1
    thrust = 300000.0  # inside [min_thrust, max_thrust]
    mass_rate = -thrust / (p.isp * p.g0)

    times = np.array([0.0, dt, 2 * dt])
    states = np.array([
        _state(z=20.0, m=p.initial_mass),
        _state(z=10.0, m=p.initial_mass + mass_rate * dt),
        _state(z=0.0, m=p.initial_mass + mass_rate * 2 * dt),
    ])

    report = audit_trajectory(times, states, p, label="clean")

    assert total_violations(report) == 0


def test_mass_dropping_too_fast_is_a_thrust_violation():
    """
    If mass drops faster than any legal thrust could cause, the
    RECONSTRUCTED thrust implied by that mass loss must exceed
    max_thrust - the audit has no other way to "see" thrust directly.
    """
    p = VehicleParams()
    dt = 0.1
    # An implied thrust far above max_thrust.
    illegal_mass_rate = -(p.max_thrust * 3.0) / (p.isp * p.g0)

    times = np.array([0.0, dt, 2 * dt])
    states = np.array([
        _state(z=20.0, m=p.initial_mass),
        _state(z=10.0, m=p.initial_mass + illegal_mass_rate * dt),
        _state(z=5.0, m=p.initial_mass + illegal_mass_rate * 2 * dt),
    ])

    report = audit_trajectory(times, states, p, label="too-fast-burn")

    assert report["thrust_violations"] > 0
    assert report["thrust_max_excess_n"] > 0


def test_altitude_violation_mid_flight_is_caught_but_final_step_is_not():
    """
    z going negative in the MIDDLE of the flight is a real violation;
    z reaching exactly 0 only at the FINAL step is the expected
    discretization artifact (the sim's own stop condition), reported
    via touchdown_overshoot_m instead of counted as a violation.
    """
    p = VehicleParams()
    dt = 0.1

    mid_flight_violation_states = np.array([
        _state(z=5.0, m=p.initial_mass),
        _state(z=-2.0, m=p.initial_mass),  # violation: negative mid-flight
        _state(z=0.0, m=p.initial_mass),
    ])
    times = np.array([0.0, dt, 2 * dt])

    report_violation = audit_trajectory(times, mid_flight_violation_states, p, label="mid-flight-dip")
    assert report_violation["altitude_violations"] > 0

    clean_final_step_states = np.array([
        _state(z=5.0, m=p.initial_mass),
        _state(z=2.0, m=p.initial_mass),
        _state(z=0.0, m=p.initial_mass),  # only the final step touches 0
    ])
    report_clean = audit_trajectory(times, clean_final_step_states, p, label="final-step-only")
    assert report_clean["altitude_violations"] == 0


def test_reconstruct_thrust_and_tilt_rates_round_trip_exactly():
    """
    Feed reconstruct_thrust/reconstruct_tilt_rates a states array built
    from a KNOWN constant thrust/alpha_rate/beta_rate, and assert the
    reconstructed values match what was fed in - the module's own
    docstring claims this is exact, not approximate.
    """
    p = VehicleParams()
    dt = 0.1
    thrust = 400000.0
    alpha_rate = 0.05
    beta_rate = -0.03
    mass_rate = -thrust / (p.isp * p.g0)

    times = np.array([0.0, dt, 2 * dt])
    states = np.array([
        _state(z=100.0, m=p.initial_mass, alpha=0.0, beta=0.0),
        _state(z=90.0, m=p.initial_mass + mass_rate * dt,
               alpha=alpha_rate * dt, beta=beta_rate * dt),
        _state(z=80.0, m=p.initial_mass + mass_rate * 2 * dt,
               alpha=alpha_rate * 2 * dt, beta=beta_rate * 2 * dt),
    ])

    thrust_est = reconstruct_thrust(states, times, p)
    alpha_rate_est, beta_rate_est, _, _ = reconstruct_tilt_rates(states, times, p)

    assert thrust_est == pytest.approx([thrust, thrust])
    assert alpha_rate_est == pytest.approx([alpha_rate, alpha_rate])
    assert beta_rate_est == pytest.approx([beta_rate, beta_rate])


def test_audit_trajectory_cross_checks_against_real_logged_controls():
    """
    Only simulate_mpc() returns its own raw control history - when
    `controls` is given, audit_trajectory() cross-checks the
    reconstruction against it as a sanity check on the METHOD itself,
    not just the simulation. Controls built to exactly match the
    states below -> reconstruction error should be ~0.
    """
    p = VehicleParams()
    dt = 0.1
    thrust = 350000.0
    alpha_rate = 0.02
    beta_rate = 0.0
    mass_rate = -thrust / (p.isp * p.g0)

    times = np.array([0.0, dt, 2 * dt])
    states = np.array([
        _state(z=100.0, m=p.initial_mass, alpha=0.0, beta=0.0),
        _state(z=90.0, m=p.initial_mass + mass_rate * dt, alpha=alpha_rate * dt, beta=0.0),
        _state(z=80.0, m=p.initial_mass + mass_rate * 2 * dt, alpha=alpha_rate * 2 * dt, beta=0.0),
    ])
    controls = np.array([
        [thrust, alpha_rate, beta_rate],
        [thrust, alpha_rate, beta_rate],
    ])

    report = audit_trajectory(times, states, p, controls=controls, label="cross-check")

    assert report["thrust_reconstruction_max_error_n"] == pytest.approx(0.0, abs=1e-6)
    assert report["alpha_rate_reconstruction_max_error_rad_s"] == pytest.approx(0.0, abs=1e-6)
    assert report["beta_rate_reconstruction_max_error_rad_s"] == pytest.approx(0.0, abs=1e-6)
