import numpy as np

def clamp_control(control, params):
    """
    Clips a raw control command [thrust, alpha_rate, beta_rate] to the
    vehicle's physical limits: thrust to [min_thrust, max_thrust],
    alpha_rate/beta_rate to [-max_tilt_rate, +max_tilt_rate]. Protects
    against unrealistic commands from a controller/optimizer/test.
    """
    thrust, alpha_rate, beta_rate = control

    clamped_thrust = np.clip(thrust, params.min_thrust, params.max_thrust)
    clamped_alpha_rate = np.clip(alpha_rate, -params.max_tilt_rate, params.max_tilt_rate)
    clamped_beta_rate = np.clip(beta_rate, -params.max_tilt_rate, params.max_tilt_rate)

    return np.array([clamped_thrust, clamped_alpha_rate, clamped_beta_rate])

def clamp_state_angles(state, params):
    """
    Clips the tilt angles stored in the state (indices 7, 8) to
    [-max_tilt_angle, +max_tilt_angle]. Needed because alpha/beta are
    now integrated forward over time (via alpha_rate/beta_rate in
    dynamics()) and could otherwise drift past the gimbal's physical
    range after many steps.
    """
    state = np.array(state, dtype=float, copy=True)
    state[7] = np.clip(state[7], -params.max_tilt_angle, params.max_tilt_angle)
    state[8] = np.clip(state[8], -params.max_tilt_angle, params.max_tilt_angle)
    return state
