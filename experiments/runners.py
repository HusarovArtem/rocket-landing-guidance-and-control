import numpy as np

from rocket_landing.controllers.mpc import simulate_mpc
from rocket_landing.controllers.pid import PIDController
from rocket_landing.metrics import landing_summary
from rocket_landing.params import VehicleParams
from rocket_landing.reference import LandingTarget
from rocket_landing.simulation import simulate_guidance, simulate_pid


def nominal_scenario():
    """
    The one standardized starting state used across every experiment
    for BOTH PID and MPC: x=100m, y=50m, z=500m up, falling at
    vz=-50m/s, full tank. Centralized here so no experiment re-types
    the same numbers by hand and risks an unfair, typo'd comparison.
    """
    params = VehicleParams()
    return np.array([100.0, 50.0, 500.0, 0.0, 0.0, -50.0, params.initial_mass, 0.0, 0.0])


def run_pid(state0, params, dt=0.05, wind=None, drag=False):
    """
    Runs the ORIGINAL flat-gain cascade-PID controller (steps 25-29) on
    state0. Returns (times, states, summary) where summary is the
    usual landing_summary() dict plus a "controller" label.

    NOTE ON TUNING: these gains (and any others tried - see
    project_pid_tuning_overfit_finding memory) were found fundamentally
    unable to generalize past the nominal scenario alone (0/16 on the
    grid, 0/20 on a Monte-Carlo-style sweep). Kept as-is, unchanged, so
    it stays a meaningful "classic PID" baseline to compare
    run_guidance() and run_mpc() against, rather than quietly becoming
    something else.
    """
    pid_vz = PIDController(kp=1500.0, ki=50.0, kd=800.0)
    pid_x = PIDController(kp=500.0, ki=0.0, kd=2000.0)
    pid_y = PIDController(kp=500.0, ki=0.0, kd=2000.0)

    times, states = simulate_pid(state0, pid_vz, pid_x, pid_y, params, dt, wind, drag)

    target = LandingTarget()
    summary = landing_summary(times, states, target, state0[6])
    summary["controller"] = "PID"

    return times, states, summary


def run_guidance(state0, params, dt=0.05, wind=None, drag=False, margin=1.50):
    """
    Runs the NEW closed-form guidance controller («управление по
    наведению») on state0 - no PID terms anywhere, see
    simulate_guidance()'s docstring. Returns (times, states, summary)
    in the same shape as run_pid()/run_mpc(), so all three are directly
    comparable in one table.

    Validated: 16/16 on the grid, 20/20 on a Monte-Carlo-style sweep
    (vs 0/16, 0/20 for run_pid() under the SAME current VehicleParams -
    see project_pid_tuning_overfit_finding memory). Needs
    max_thrust>=~650000 (see params.py) - the guidance law itself isn't
    thrust-starved below that, but the old 400000-450000N ceiling was.
    """
    times, states = simulate_guidance(state0, params, dt, wind, drag, margin=margin, tilt_rate_gain=20.0)

    target = LandingTarget()
    summary = landing_summary(times, states, target, state0[6])
    summary["controller"] = "Guidance"

    return times, states, summary


def run_mpc(state0, params, weights, N=30, dt=0.1, max_steps=2000, warm_start=True, wind=None, real_params=None, shrink_horizon_to=None, eps_r=None, eps_v=None, drag=False,
            planning_isp_margin=1.0, planning_thrust_margin=1.0):
    """
    Runs the receding-horizon MPC loop on state0. Returns
    (times, states, summary) in the same shape as run_pid(), plus
    MPC-only extras (solver_failures, avg_iterations).

    planning_isp_margin/planning_thrust_margin: see
    mpc.py's derated_planning_params() - deliberately pessimistic
    engine model for the NLP's own planning, defaults to 1.0 (no
    change, i.e. plans against the same params it's given).
    """
    target = LandingTarget()

    times, states, controls, iter_counts, solve_failed, solve_times = simulate_mpc(
        state0, params, weights, target, N, dt, max_steps=max_steps,
        warm_start=warm_start, wind=wind, real_params=real_params,
        shrink_horizon_to=shrink_horizon_to, eps_r=eps_r, eps_v=eps_v, drag=drag,
        planning_isp_margin=planning_isp_margin, planning_thrust_margin=planning_thrust_margin
    )

    summary = landing_summary(times, states, target, state0[6])
    summary["controller"] = "MPC"
    summary["solver_failures"] = sum(solve_failed)
    summary["avg_iterations"] = sum(iter_counts) / len(iter_counts)
    summary["step_solve_times_s"] = solve_times

    return times, states, summary
