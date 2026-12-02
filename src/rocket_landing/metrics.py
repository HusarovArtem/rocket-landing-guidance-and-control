import numpy as np


def landing_position_error(final_state, target):
    """Straight-line distance (x, y AND z) between touchdown and target.position."""
    position = final_state[0:3]
    error_vector = position - target.position
    return float(np.linalg.norm(error_vector))


def landing_speed(final_state):
    """Speed magnitude (all 3 axes combined) at touchdown."""
    velocity = final_state[3:6]
    return float(np.linalg.norm(velocity))


def fuel_used(initial_mass, final_state):
    """Kilograms of propellant burned over the whole flight."""
    final_mass = final_state[6]
    return float(initial_mass - final_mass)

def landing_summary(times, states, target, initial_mass):
    """
    Bundles the three metrics above (plus flight time and a landed
    flag) into one dict, computed from the final recorded state.
    landed is True only if z actually reached <= 0 - distinguishes a
    real touchdown from running out of fuel while still airborne.
    """
    final_state = states[-1]
    return {
        "flight_time_s": float(times[-1]),
        "position_error_m": landing_position_error(final_state, target),
        "touchdown_speed_mps": landing_speed(final_state),
        "fuel_used_kg": fuel_used(initial_mass, final_state),
        "landed": bool(final_state[2] <= 0.0)
    }
