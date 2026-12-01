import numpy as np

def clamp_control(control, params):
    """
    Takes a RAW control command [thrust, alpha, beta] - which might come
    from a sloppy hand-written test, a not-yet-trained controller, or an
    optimizer that momentarily asked for something unrealistic - and
    returns a NEW control vector that respectts the physical limits of
    the engine and the steering mechanism:


        thrust       -> clipped to [params.min_thrust, params.max_thrust]
        alpha_rate   -> clipped to [-params.max_tilt_angle, +params.max_tilt_angle]
        beta_rate    -> clipped to [-params.max_tilt_angle, +params.max_tilt_angle]
    """
    thrust, alpha_rate, beta_rate = control

    clamped_thrust = np.clip(thrust, params.min_thrust, params.max_thrust)
    clamped_alpha_rate = np.clip(alpha_rate, -params.max_tilt_rate, params.max_tilt_rate)
    clamped_beta_rate = np.clip(beta_rate, -params.max_tilt_rate, params.max_tilt_rate)

    return np.array([clamped_thrust, clamped_alpha_rate, clamped_beta_rate])

def clamp_state_angles(state, params):
    state = np.array(state, dtype=float, copy=True)
    state[7]= np.clip(state[7], -params.max_tilt_angle, params.max_tilt_angle)
    state[8]= np.clip(state[8], -params.max_tilt_angle, params.max_tilt_angle)
    return state
