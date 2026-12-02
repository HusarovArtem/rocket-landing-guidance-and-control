import numpy as np


class Wind:
    """
    Simplified wind model: a constant acceleration disturbance,
    independent of the rocket's velocity or orientation. Not a
    physically complete aerodynamic model (that's drag_acceleration in
    dynamics.py) - just a simple way to test PID/MPC robustness against
    an external disturbance neither controller knows about in advance.
    """

    def __init__(self, ax=0.0, ay=0.0, az=0.0):
        self.ax = ax  # m/s^2
        self.ay = ay  # m/s^2
        self.az = az  # m/s^2 (usually 0 - wind is normally horizontal)

    def acceleration(self):
        return np.array([self.ax, self.ay, self.az])
