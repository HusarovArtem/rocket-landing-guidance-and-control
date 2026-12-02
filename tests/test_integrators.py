import numpy as np

from rocket_landing.params import VehicleParams
from rocket_landing.integrators import euler_step, rk4_step


def test_rk4_is_more_accurate_that_euler_on_free_fall():
    """
    Simulates 1 second of free fall with both integrators (10 steps of
    dt=0.1), then compares each one's final height against the exact
    textbook formula - RK4's error should be dramatically smaller.
    """
    p = VehicleParams()
    dt = 0.1
    n_steps = 10

    state_euler = np.array([0.0, 0.0, 1000.0, 0.0, 0.0, 0.0, p.initial_mass, 0.0, 0.0])
    state_rk4 = np.array([0.0, 0.0, 1000.0, 0.0, 0.0, 0.0, p.initial_mass, 0.0, 0.0])
    control = np.array([0.0, 0.0, 0.0])  # pure free fall

    for _ in range(n_steps):
        state_euler = euler_step(state_euler, control, p, dt)
        state_rk4 = rk4_step(state_rk4, control, p, dt)

    t = n_steps * dt
    exact_z = 1000.0 - 0.5 * p.g * t**2

    euler_error = abs(state_euler[2] - exact_z)
    rk4_error = abs(state_rk4[2] - exact_z)

    assert rk4_error < 1e-6
    assert euler_error > 0.1
    # The actual point of the test: RK4's error must be 1000x smaller, not just "a bit better".
    assert rk4_error < euler_error / 1000
