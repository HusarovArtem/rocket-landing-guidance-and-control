import numpy as np
import pytest

from rocket_landing.params import VehicleParams
from rocket_landing.actuators import clamp_control, clamp_state_angles


def test_clamp_control_passes_through_when_inside_bounds():
    """A control already inside every limit should come back unchanged."""
    p = VehicleParams()
    control = np.array([300000.0, 0.1, -0.1])

    clamped = clamp_control(control, p)

    assert clamped == pytest.approx([300000.0, 0.1, -0.1])


def test_clamp_control_clamps_thrust_below_min():
    """Thrust under min_thrust must clamp UP to min_thrust, not to 0."""
    p = VehicleParams()
    control = np.array([0.0, 0.0, 0.0])

    clamped = clamp_control(control, p)

    assert clamped[0] == p.min_thrust


def test_clamp_control_clamps_thrust_above_max():
    """Thrust over max_thrust must clamp DOWN to max_thrust."""
    p = VehicleParams()
    control = np.array([p.max_thrust + 50000.0, 0.0, 0.0])

    clamped = clamp_control(control, p)

    assert clamped[0] == p.max_thrust


def test_clamp_control_clamps_tilt_rates_independently():
    """
    alpha_rate over its limit and beta_rate under its (negative) limit
    in the SAME call must each clamp to their own bound - a bug that
    clamped both to the same value, or only clamped one, would not be
    caught by testing them one at a time.
    """
    p = VehicleParams()
    control = np.array([300000.0, p.max_tilt_rate + 1.0, -(p.max_tilt_rate + 1.0)])

    clamped = clamp_control(control, p)

    assert clamped[1] == p.max_tilt_rate
    assert clamped[2] == -p.max_tilt_rate


def test_clamp_state_angles_is_exact_no_op_inside_bounds():
    """
    A state already within +-max_tilt_angle must come back byte-
    identical - np.array_equal, not approx, because this must be a
    true no-op, not just numerically close.
    """
    p = VehicleParams()
    state = np.array([0.0, 0.0, 500.0, 0.0, 0.0, 0.0, 25000.0, 0.1, -0.1])

    clamped = clamp_state_angles(state, p)

    assert np.array_equal(clamped, state)


def test_clamp_state_angles_clamps_only_alpha_and_beta():
    """
    alpha (index 7) over +max_tilt_angle and beta (index 8) under
    -max_tilt_angle both clamp to their respective bound; every other
    entry in the 9-vector is untouched.
    """
    p = VehicleParams()
    state = np.array(
        [10.0, 20.0, 500.0, 1.0, 2.0, -3.0, 25000.0,
         p.max_tilt_angle + 1.0, -(p.max_tilt_angle + 1.0)]
    )

    clamped = clamp_state_angles(state, p)

    assert clamped[7] == p.max_tilt_angle
    assert clamped[8] == -p.max_tilt_angle
    assert np.array_equal(clamped[0:7], state[0:7])


def test_clamp_state_angles_returns_a_copy_not_an_alias():
    """
    The function is documented to return a copy (copy=True in the
    source) - mutating the ORIGINAL after the call must not change the
    already-returned array, locking in that it isn't aliasing memory.
    """
    p = VehicleParams()
    state = np.array([0.0, 0.0, 500.0, 0.0, 0.0, 0.0, 25000.0, 0.1, -0.1])

    clamped = clamp_state_angles(state, p)
    clamped_before_mutation = clamped.copy()

    state[7] = 999.0

    assert np.array_equal(clamped, clamped_before_mutation)
