import numpy as np


def reconstruct_thrust(states, times, params):
    """
    Exactly reconstructs the thrust history from the mass trajectory
    alone, with no approximation error (up to floating point) - not
    just an estimate. Works because: (1) control is held constant
    across one RK4 step (zero-order hold, see rk4_step()), and (2) the
    mass-flow equation dm/dt = -thrust/(isp*g0) does not depend on
    mass itself, so RK4 integrates it exactly, same as plain Euler
    would: m[i+1] = m[i] - thrust*dt/(isp*g0). Inverting that recovers
    thrust = -isp*g0*(m[i+1]-m[i])/dt exactly.

    This lets the constraint audit below work uniformly across PID,
    Guidance, and MPC even though only simulate_mpc() happens to also
    return its raw control history - simulate_pid()/simulate_guidance()
    don't, but their logged state trajectory is enough on its own.
    """
    mass = states[:, 6]
    dt = np.diff(times)
    dm = np.diff(mass)
    return -params.isp * params.g0 * dm / dt


def reconstruct_tilt_rates(states, times, params):
    """
    Same exactness argument as reconstruct_thrust() applies to
    alpha_rate/beta_rate: dalpha/dt = alpha_rate (and likewise for
    beta) is also control-held-constant and state-independent, so RK4
    integrates it exactly too - EXCEPT where clamp_state_angles()
    clips the angle to the mechanical stop (+-max_tilt_angle) right
    after integration, which makes that one step's finite difference
    read LOWER than the true commanded rate. Steps already sitting at
    the stop are flagged separately (at_alpha_stop/at_beta_stop) so
    the audit doesn't mistake "pinned against the mechanical limit"
    for "commanded rate exceeded its own bound".
    """
    alpha, beta = states[:, 7], states[:, 8]
    dt = np.diff(times)
    alpha_rate = np.diff(alpha) / dt
    beta_rate = np.diff(beta) / dt
    at_alpha_stop = np.isclose(np.abs(alpha[1:]), params.max_tilt_angle, atol=1e-9)
    at_beta_stop = np.isclose(np.abs(beta[1:]), params.max_tilt_angle, atol=1e-9)
    return alpha_rate, beta_rate, at_alpha_stop, at_beta_stop


def audit_trajectory(times, states, params, controls=None, label=""):
    """
    Independent, post-hoc audit of every hard physical bound along a
    logged (times, states) flight: thrust in [min_thrust, max_thrust],
    tilt rate in [-max_tilt_rate, max_tilt_rate], mass >= dry_mass,
    tilt angle in [-max_tilt_angle, max_tilt_angle], altitude z >= 0
    while still airborne. Thrust/tilt-rate are reconstructed exactly
    from the state history (see reconstruct_thrust()/
    reconstruct_tilt_rates() above), so this applies the same way to
    PID, Guidance, and MPC.

    The final recorded state is special-cased for mass and altitude:
    the simulation loop's own stop condition is "mass just dropped to
    dry_mass" or "z just crossed 0", so the LAST state crossing that
    boundary by a small, one-step-bounded amount is an expected
    discretization artifact, not a violation - reported separately
    (final_step_mass_undershoot_kg/touchdown_overshoot_m) rather than
    counted as one.

    If `controls` is given (only simulate_mpc() returns its own),
    the reconstruction is cross-checked against the real logged
    controls - a sanity check on the method itself, not just the
    simulation.
    """
    tol = 1e-6  # floating-point slack, not physical slack

    thrust_est = reconstruct_thrust(states, times, params)
    alpha_rate_est, beta_rate_est, at_alpha_stop, at_beta_stop = reconstruct_tilt_rates(states, times, params)

    report = {"label": label, "n_steps": len(states) - 1}

    report["thrust_violations"] = int(np.sum(
        (thrust_est < params.min_thrust - tol) | (thrust_est > params.max_thrust + tol)
    ))
    report["thrust_max_excess_n"] = float(max(
        0.0,
        float(np.max(thrust_est - params.max_thrust)),
        float(np.max(params.min_thrust - thrust_est)),
    ))

    tilt_rate_violation_mask = (
        ((np.abs(alpha_rate_est) > params.max_tilt_rate + tol) & ~at_alpha_stop)
        | ((np.abs(beta_rate_est) > params.max_tilt_rate + tol) & ~at_beta_stop)
    )
    report["tilt_rate_violations"] = int(np.sum(tilt_rate_violation_mask))
    report["tilt_rate_max_excess_rad_s"] = float(max(
        0.0,
        float(np.max(np.abs(alpha_rate_est[~at_alpha_stop]) - params.max_tilt_rate)) if np.any(~at_alpha_stop) else 0.0,
        float(np.max(np.abs(beta_rate_est[~at_beta_stop]) - params.max_tilt_rate)) if np.any(~at_beta_stop) else 0.0,
    ))

    mass = states[:, 6]
    report["mass_violations"] = int(np.sum(mass[:-1] < params.dry_mass - tol))
    report["mass_max_excess_kg"] = float(max(0.0, params.dry_mass - np.min(mass[:-1]))) if len(mass) > 1 else 0.0
    report["final_step_mass_undershoot_kg"] = float(max(0.0, params.dry_mass - mass[-1]))

    alpha, beta = states[:, 7], states[:, 8]
    report["tilt_angle_violations"] = int(np.sum(
        (np.abs(alpha) > params.max_tilt_angle + tol) | (np.abs(beta) > params.max_tilt_angle + tol)
    ))
    report["tilt_angle_max_excess_rad"] = float(max(
        0.0,
        float(np.max(np.abs(alpha)) - params.max_tilt_angle),
        float(np.max(np.abs(beta)) - params.max_tilt_angle),
    ))

    z = states[:, 2]
    report["altitude_violations"] = int(np.sum(z[:-1] < -tol))
    report["altitude_max_excess_m"] = float(max(0.0, -np.min(z[:-1]))) if len(z) > 1 else 0.0
    report["touchdown_overshoot_m"] = float(max(0.0, -z[-1]))

    if controls is not None:
        real_thrust = controls[:, 0]
        real_alpha_rate = controls[:, 1]
        real_beta_rate = controls[:, 2]
        report["thrust_reconstruction_max_error_n"] = float(np.max(np.abs(thrust_est - real_thrust)))
        report["alpha_rate_reconstruction_max_error_rad_s"] = float(np.max(np.abs(alpha_rate_est - real_alpha_rate)))
        report["beta_rate_reconstruction_max_error_rad_s"] = float(np.max(np.abs(beta_rate_est - real_beta_rate)))

    return report


def total_violations(report):
    return (report["thrust_violations"] + report["tilt_rate_violations"]
            + report["mass_violations"] + report["tilt_angle_violations"]
            + report["altitude_violations"])
