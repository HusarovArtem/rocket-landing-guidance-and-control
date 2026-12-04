import numpy as np

from rocket_landing.reference import LandingTarget


def test_landing_target_is_the_origin_at_rest():
    """
    No logic to test here beyond the values themselves - a soft
    landing means position AND velocity both zero, mass deliberately
    excluded (fuel remaining is a constraint, not part of the target).
    """
    target = LandingTarget()

    assert np.array_equal(target.position, [0.0, 0.0, 0.0])
    assert np.array_equal(target.velocity, [0.0, 0.0, 0.0])
