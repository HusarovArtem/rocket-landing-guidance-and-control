from rocket_landing.dynamics import dynamics


def euler_step(state, control, params, dt):
    """
    Advances state by one step dt using Euler integration: assumes the
    current rate of change (dynamics()) stays constant for the whole
    step. Simple but only first-order accurate - kept around for the
    RK4-vs-Euler accuracy comparison test, not used by the simulators.
    """
    derivative = dynamics(state, control, params)
    return state + dt * derivative

def rk4_step(state, control, params, dt, wind=None, drag=False):
    """
    Advances state by one step dt using classic 4th-order Runge-Kutta:
    samples the derivative 4 times across the step (start, two
    midpoint probes, end) and combines them with weights (1,2,2,1)/6.
    Much more accurate than euler_step() for the same dt - this is the
    integrator every simulator in this project actually uses.
    """
    k1 = dynamics(state, control, params, wind, drag)
    k2 = dynamics(state + dt / 2 * k1, control, params, wind, drag)
    k3 = dynamics(state + dt / 2 * k2, control, params, wind, drag)
    k4 = dynamics(state + dt * k3, control, params, wind, drag)
    return state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
