import numpy as np

from rocket_landing.actuators import clamp_control, clamp_state_angles
from rocket_landing.integrators import rk4_step


def simulate(state0, control, params, dt, max_steps=100000):
    """
    Open-loop simulation: repeatedly applies the SAME constant control
    (no feedback at all) until the rocket reaches the ground (z <= 0)
    or max_steps is hit. Mainly useful for quick physics sanity checks.

    Returns (times, states): states[-1] is the final/landing state.
    """
    times = [0.0]
    states = [np.array(state0, dtype=float)]

    for i in range(max_steps):
        current_state = states[-1]

        next_state = rk4_step(current_state, control, params, dt)
        next_state = clamp_state_angles(next_state, params)
        times.append(times[-1] + dt)
        states.append(next_state)

        if next_state[2] <= 0.0:
            break

    return np.array(times), np.array(states)

def simulate_vertical_pid(state0, pid, params, dt, max_steps=100000):
    """
    Closed-loop, vertical-only landing: at every step, feeds the
    vertical-speed error (target vz=0) into `pid` and uses
    hover_thrust + correction as the commanded thrust. alpha/beta stay
    at 0 throughout - no horizontal control at all. Superseded by
    simulate_pid() below for anything that needs 3D control; kept here
    as the minimal single-axis case.

    hover_thrust (= mass * g) gives the PID a head start at "just
    holding the rocket up", so its output only has to supply the
    correction needed to kill the remaining vz, not relearn gravity.
    """
    times = [0.0]
    states = [np.array(state0, dtype=float)]

    for i in range(max_steps):
        current_state = states[-1]
        vz = current_state[5]
        mass = current_state[6]

        error = 0.0 - vz
        correction = pid.compute(error, dt)

        hover_thrust = mass * params.g
        control = clamp_control(
            np.array([hover_thrust + correction, 0.0, 0.0]), params
        )

        next_state = rk4_step(current_state, control, params, dt)
        next_state = clamp_state_angles(next_state, params)
        times.append(times[-1] + dt)
        states.append(next_state)

        if next_state[2] <= 0.0:
            break
        if next_state[6] <= params.dry_mass:
            break

    return np.array(times), np.array(states)

def simulate_pid(state0, pid_vz, pid_x, pid_y, params, dt, wind=None, drag=False, max_steps=100000, tilt_rate_gain=5.0):
    """
    The ORIGINAL cascade-PID landing controller (steps 25-29): pid_vz
    tracks a fixed vz=0 target (thrust = hover_thrust + correction);
    pid_x/pid_y steer back to x=0, y=0 by commanding tilt-angle RATES,
    converted from a desired horizontal force via the small-angle
    approximation thrust_x ~= thrust * alpha (max_tilt_angle is only
    about 20 degrees). pid_x/pid_y run on POSITION error, not velocity
    error - the D term of a PID on position is secretly -velocity, so
    a single position-PID also damps horizontal velocity for free.

    Kept as its own function (not deleted) specifically to stay
    comparable against simulate_guidance() below - see that function's
    docstring and project_pid_tuning_overfit_finding memory for why a
    flat-gain PID like this one cannot be tuned to generalize past the
    single nominal scenario (0/16 on the grid, 0/20 on the Monte Carlo
    sweep, with ANY gains tried), independently of which VehicleParams
    it's run against.
    """
    times = [0.0]
    states = [np.array(state0, dtype=float)]

    for i in range(max_steps):
        current_state = states[-1]
        x, y, z = current_state[0:3]
        vz = current_state[5]
        mass = current_state[6]
        alpha, beta = current_state[7:9]

        # --- vertical control ---
        vz_error = 0.0 - vz
        vz_correction = pid_vz.compute(vz_error, dt)
        thrust = mass * params.g + vz_correction

        # --- horizontal control ---
        x_error = 0.0 - x
        y_error = 0.0 - y
        desired_fx = pid_x.compute(x_error, dt)
        desired_fy = pid_y.compute(y_error, dt)

        # Guard against dividing by a tiny/zero thrust (thrust here is
        # pre-clamp) before converting the desired force to an angle.
        safe_thrust = max(thrust, params.min_thrust)
        desired_alpha = desired_fx / safe_thrust
        desired_beta = desired_fy / safe_thrust

        alpha_rate_cmd = tilt_rate_gain * (desired_alpha - alpha)
        beta_rate_cmd = tilt_rate_gain * (desired_beta - beta)

        control = clamp_control(np.array([thrust, alpha_rate_cmd, beta_rate_cmd]), params)

        next_state = rk4_step(current_state, control, params, dt, wind, drag)
        next_state = clamp_state_angles(next_state, params)
        times.append(times[-1] + dt)
        states.append(next_state)

        if next_state[2] <= 0.0:
            break
        if next_state[6] <= params.dry_mass:
            break

    return np.array(times), np.array(states)

def simulate_guidance(state0, params, dt, wind=None, drag=False, max_steps=100000, tilt_rate_gain=20.0, margin=1.50):
    """
    The NEW closed-form guidance controller («управление по наведению»)
    - no PID terms at all, unlike simulate_pid() above, which it is
    meant to be directly compared against (same VehicleParams, same
    scenarios) in the thesis.

    Vertical axis: a direct nonlinear "suicide burn" feedback law - at
    every step, a_required = vz^2 / (2*z) is exactly the deceleration
    needed to reach vz=0 right at the ground from the CURRENT state, so
    thrust = mass*(g + margin*a_required) is self-correcting with no
    setpoint-tracking lag. margin>1 brakes a bit harder than the bare
    physical requirement, trading fuel for a safety margin against the
    horizontal correction below stealing some vertical thrust.

    Horizontal axes: a quadratic (ZEM/ZEV-style) terminal guidance law
    - the same family used by real powered-descent guidance (Apollo,
    SpaceX) - that drives BOTH position and velocity to zero by an
    estimated time-to-go t_go, instead of a PID reacting only to the
    position error it sees right now:
        a_cmd = -(6*pos + 4*vel*t_go) / t_go^2
    t_go is estimated kinematically from the current descent (constant-
    deceleration profile from vz to 0 over distance z has an average
    speed of |vz|/2, so t_go = 2*z/|vz|) - cheap and self-correcting
    since it is recomputed fresh from the current state every step,
    same spirit as the vertical law above. Dramatically more effective
    than a reactive position-PID at large lateral offsets: a raw PD
    needed an unrealistic ~35 degree tilt limit to correct a 200m
    offset from 500m up, while this law does it within the original 20
    degree limit by using the time budget instead of brute tilt angle.

    Validated (see project_pid_tuning_overfit_finding memory) against
    the full 16-point initial-condition grid (16/16) AND a 20-trial
    Monte-Carlo-style sweep over start position/speed/engine-mismatch
    (20/20) - not just one scenario.
    """
    times = [0.0]
    states = [np.array(state0, dtype=float)]

    for i in range(max_steps):
        current_state = states[-1]
        x, y, z = current_state[0:3]
        vx, vy, vz = current_state[3:6]
        mass = current_state[6]
        alpha, beta = current_state[7:9]

        # --- vertical control ---
        a_required = vz**2 / (2.0 * max(z, 1.0))
        thrust = mass * (params.g + margin * a_required)

        # --- horizontal control ---
        t_go = 2.0 * max(z, 1.0) / max(abs(vz), 1.0)
        ax_cmd = -(6.0 * x + 4.0 * vx * t_go) / t_go**2
        ay_cmd = -(6.0 * y + 4.0 * vy * t_go) / t_go**2
        desired_fx = mass * ax_cmd
        desired_fy = mass * ay_cmd

        # Guard against dividing by a tiny/zero thrust (thrust here is
        # pre-clamp) before converting the desired force to an angle.
        safe_thrust = max(thrust, params.min_thrust)
        desired_alpha = desired_fx / safe_thrust
        desired_beta = desired_fy / safe_thrust

        alpha_rate_cmd = tilt_rate_gain * (desired_alpha - alpha)
        beta_rate_cmd = tilt_rate_gain * (desired_beta - beta)

        control = clamp_control(np.array([thrust, alpha_rate_cmd, beta_rate_cmd]), params)

        next_state = rk4_step(current_state, control, params, dt, wind, drag)
        next_state = clamp_state_angles(next_state, params)
        times.append(times[-1] + dt)
        states.append(next_state)

        if next_state[2] <= 0.0:
            break
        if next_state[6] <= params.dry_mass:
            break

    return np.array(times), np.array(states)
