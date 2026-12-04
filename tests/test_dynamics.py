import numpy as np
import pytest

from rocket_landing.params import VehicleParams
from rocket_landing.dynamics import dynamics, free_fall_dynamics, drag_acceleration
from rocket_landing.controllers.environment import Wind


def test_free_fall_acceleration():
    """
    In the free fall (no thrust), the only acceleration should be gravity,
    pointing straight down: [0, 0, -g].
    """
    p = VehicleParams()
    state = np.array([0.0, 0.0, 1000.0, 0.0, 0.0, 0.0, p.initial_mass ])

    derivative = free_fall_dynamics(state, p)

    # derivative = [vx, vy, vz, ax, ay, az, mass_rate] - we only care about
    # the acceleration part here, i.e indies 3, 4, 5
    acceleration = derivative[3:6]

    assert acceleration == pytest.approx([0.0, 0.0, -p.g])

def test_mass_conserved_at_zero_thrust():
    """
    If thrust is 0, the engine isn't burning any fuel, so mass not change at all
    d(mass)/dt should be exactly 0 (not even a tiny nonzero number from a bug),
    regardless of gravity or relocity.
    """
    p = VehicleParams()
    state = np.array([0.0, 0.0, 1000.0, 1.0, 2.0, -3.0, p.initial_mass, 0.0, 0.0])
    control = np.array([0.0, 0.0, 0.0]) # thrust=0, alpha=0, beta=0

    derivative = dynamics(state, control, p)

    # derivative[6] is d(mass)/dt - the last element, see dynamics()
    mass_rate = derivative[6]

    assert mass_rate == 0.0

def test_wind_adds_directly_to_acceleration():
    """
    A hover control (thrust=m*g, alpha=beta=0) cancels gravity+thrust
    exactly, so whatever ax comes out is purely wind's contribution -
    with wind=Wind(ax=1.0), ax must be exactly 1.0 more than the same
    call with wind=None.
    """
    p = VehicleParams()
    state = np.array([0.0, 0.0, 500.0, 0.0, 0.0, 0.0, p.initial_mass, 0.0, 0.0])
    control = np.array([p.initial_mass * p.g, 0.0, 0.0])

    derivative_no_wind = dynamics(state, control, p, wind=None)
    derivative_with_wind = dynamics(state, control, p, wind=Wind(ax=1.0))

    assert derivative_with_wind[3] == pytest.approx(derivative_no_wind[3] + 1.0)

def test_drag_opposes_motion_and_reduces_net_acceleration():
    """
    Drag always points opposite velocity, so with a nonzero fall speed
    the drag=True acceleration must have strictly SMALLER magnitude in
    the direction of motion than drag=False - it's a braking force,
    not just "some extra term".
    """
    p = VehicleParams()
    state = np.array([0.0, 0.0, 500.0, 0.0, 0.0, -50.0, p.initial_mass, 0.0, 0.0])
    control = np.array([0.0, 0.0, 0.0])

    derivative_no_drag = dynamics(state, control, p, drag=False)
    derivative_with_drag = dynamics(state, control, p, drag=True)

    # Falling (vz<0), so drag pushes az upward (less negative) - compare
    # magnitudes of the vertical acceleration component.
    assert abs(derivative_with_drag[5]) < abs(derivative_no_drag[5])

def test_drag_acceleration_matches_the_documented_formula():
    """
    Locks in the exact formula from the docstring: F_D =
    -0.5*rho*Cd*A*|v|*v / mass, not just "something that opposes
    velocity".
    """
    p = VehicleParams()
    velocity = np.array([10.0, 0.0, 0.0])
    mass = p.initial_mass
    speed = 10.0

    expected = (
        -0.5 * p.rho * p.drag_coefficient * p.reference_area * speed * velocity
    ) / mass

    result = drag_acceleration(velocity, mass, p)

    assert result == pytest.approx(expected)
    assert result[0] < 0.0  # opposite the +x velocity