import numpy as np

from rocket_landing.controllers.environment import Wind


def test_default_wind_is_zero():
    wind = Wind()

    assert np.array_equal(wind.acceleration(), [0.0, 0.0, 0.0])


def test_wind_acceleration_is_a_pure_passthrough():
    """
    No physics here, just stored numbers coming back out - exact
    equality is fine, no float noise is involved anywhere.
    """
    wind = Wind(ax=1.5, ay=-2.0, az=0.0)

    assert np.array_equal(wind.acceleration(), [1.5, -2.0, 0.0])
