import numpy as np
import pytest

from rocket_landing.reference import LandingTarget
from rocket_landing.metrics import (
    landing_position_error,
    landing_speed,
    fuel_used,
    landing_summary,
)


def _final_state(x=0.0, y=0.0, z=0.0, vx=0.0, vy=0.0, vz=0.0, mass=25000.0):
    return np.array([x, y, z, vx, vy, vz, mass, 0.0, 0.0])


def test_landing_position_error_is_a_3_4_5_triangle():
    """Final position [3,4,0] vs. the origin target is exactly 5.0 - easy to hand-verify."""
    target = LandingTarget()
    final_state = _final_state(x=3.0, y=4.0, z=0.0)

    assert landing_position_error(final_state, target) == pytest.approx(5.0)


def test_landing_speed_is_a_3_4_5_triangle():
    """Same 3-4-5 trick, this time on velocity: [3,4,0] -> speed exactly 5.0."""
    final_state = _final_state(vx=3.0, vy=4.0, vz=0.0)

    assert landing_speed(final_state) == pytest.approx(5.0)


def test_fuel_used_is_initial_minus_final_mass():
    final_state = _final_state(mass=23000.0)

    assert fuel_used(initial_mass=25000.0, final_state=final_state) == pytest.approx(2000.0)


def test_landing_summary_marks_landed_true_when_z_reaches_ground():
    """Final z at (or below) 0 - a real touchdown."""
    target = LandingTarget()
    times = np.array([0.0, 1.0])
    states = np.array([_final_state(z=10.0), _final_state(z=0.0)])

    summary = landing_summary(times, states, target, initial_mass=25000.0)

    assert summary["landed"] is True


def test_landing_summary_marks_landed_false_when_still_airborne():
    """
    The bug this flag exists to catch (rozdzial_08_metodyka.md, metrics
    section): running out of fuel a few meters above the pad must NOT
    be reported as a landing, even though position/speed numbers alone
    might look fine.
    """
    target = LandingTarget()
    times = np.array([0.0, 1.0])
    states = np.array([_final_state(z=50.0), _final_state(z=30.0, mass=20000.0)])

    summary = landing_summary(times, states, target, initial_mass=25000.0)

    assert summary["landed"] is False
