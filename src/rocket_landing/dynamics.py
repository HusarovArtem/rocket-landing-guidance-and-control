import numpy as np

def free_fall_dynamics(state, params):
    """
    d(state)/dt under gravity alone, no thrust. 7-element legacy state
    [x,y,z,vx,vy,vz,m] - kept only for the early free-fall sanity test;
    the real pipeline uses dynamics() below instead.
    """
    velocity = state[3:6]
    acceleration = np.array([0.0, 0.0, 0.0 - params.g])
    mass_rate = 0.0
    return np.concatenate([velocity, acceleration, [mass_rate]])

def thrust_direction(alpha, beta):
    """
    Unit vector the thrust points along, given tilt angles alpha (tilt
    around y, changes x-component) and beta (tilt around x, changes
    y-component), both in radians from straight up (+z). alpha=beta=0
    gives [0, 0, 1]. sin/cos combination guarantees unit length for any
    alpha, beta.
    """
    x = np.sin(alpha) * np.cos(beta)
    y = np.sin(beta)
    z = np.cos(alpha) * np.cos(beta)

    return np.array([x, y, z])

def dynamics(state, control, params, wind=None, drag=False):
    """
    Full equations of motion: gravity + engine thrust + fuel burn
    (+ optional wind/drag). This is the rate-control model used by the
    whole pipeline:

        state   = [x, y, z, vx, vy, vz, m, alpha, beta]      (9)
        control = [thrust, alpha_rate, beta_rate]             (3)

    thrust is in Newtons, not yet clamped to [min_thrust, max_thrust] -
    that's enforced by the caller (actuators.clamp_control), not here.
    alpha_rate/beta_rate are how fast the tilt angles alpha/beta change,
    in rad/s - the actual tilt angles live in the state, not the
    control, because the gimbal can't snap to a new angle instantly
    (see params.max_tilt_rate).
    """
    velocity = state[3:6]
    mass = state[6]
    alpha = state[7]
    beta = state[8]

    thrust, alpha_rate, beta_rate = control

    gravity_acceleration = np.array([0.0, 0.0, 0.0 - params.g])

    direction = thrust_direction(alpha, beta)
    thrust_acceleration = thrust * direction / mass

    acceleration = gravity_acceleration + thrust_acceleration

    if wind is not None:
        acceleration = acceleration + wind.acceleration()

    if drag:
        acceleration = acceleration + drag_acceleration(velocity, mass, params)

    # Mass flow equation: bigger thrust burns fuel faster. Negative
    # because mass is decreasing (burning propellant, not gaining it).
    mass_rate = -thrust / (params.isp * params.g0)

    return np.concatenate([velocity, acceleration, [mass_rate], [alpha_rate, beta_rate]])

def drag_acceleration(velocity, mass, params):
    """
    Air-resistance acceleration: F_D = -0.5 * rho * C_D * A * |v| * v.
    Always points opposite the current velocity, grows with the square
    of speed (matters most early in a fast fall, negligible near the
    pad). Returns an acceleration (force/mass), ready to add straight
    into dynamics()'s other acceleration terms.
    """
    speed = np.linalg.norm(velocity)
    drag_force = (
        -0.5 * params.rho * params.drag_coefficient * params.reference_area
        * speed * velocity
    )
    return drag_force / mass
