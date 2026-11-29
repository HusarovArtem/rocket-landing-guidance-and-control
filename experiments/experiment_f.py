
from experiments.runners import nominal_scenario, run_pid, run_mpc
from rocket_landing.controllers.mpc import MpcWeights
from rocket_landing.params import VehicleParams


def experiment_f_drag():
    """
    Experiment F (step 49): turn on air drag on the REAL rocket only,
    using the step-47 guided descent MPC config (N=240, dt=0.1,
    shrink_horizon_to=10, eps_r=2.0, eps_v=0.15 - the one config in the
    whole project that has actually met the soft-landing bar, see
    check_step47_part2.py) - so we're testing whether drag breaks an
    ALREADY-WORKING config, exactly like step 48 tested Isp mistmatch
    against the same config.
    """
    params = VehicleParams()
    weights = MpcWeights()
    state0 = nominal_scenario()

    mpc_kwargs = dict(N=240, dt=0.1, shrink_horizon_to=10, eps_r=2.0, eps_v=0.15)

    _, _, pid_no_drag = run_pid(state0, params, drag=False)
    _, _, pid_drag = run_pid(state0, params, drag=True)
    _, _, mpc_no_drag = run_mpc(state0, params, weights, drag=False, **mpc_kwargs)
    _, _, mpc_drag = run_mpc(state0, params, weights, drag=True, **mpc_kwargs)

    print(f"{'Metric':<28}{'PID (no drag)':>16}{'PID (drag)':>16}"
          f"{'MPC (no drag)':>16}{'MPC (drag)':>14}")

    for key, label in (("position_error_m", "Position error [m]"),
                       ("touchdown_speed_mps", "Touchdown speed [m/s"),
                       ("fuel_used_kg", "Fuel used [kg]"),
                       ("landed", "Landed")):
        print(f"{label:<28}{pid_no_drag[key]:>16}{pid_drag[key]:>14}"
              f"{mpc_no_drag[key]:>16}{mpc_drag[key]:>14}")

    print(f"\nMPC solver failures (no drag): {mpc_no_drag['solver_failures']}")
    print(f"MPC solver failures ( drag): {mpc_drag['solver_failures']}")

    return pid_no_drag, pid_drag, mpc_no_drag, mpc_drag
