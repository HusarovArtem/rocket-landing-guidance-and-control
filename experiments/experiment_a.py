from experiments.runners import nominal_scenario, run_pid, run_guidance, run_mpc
from rocket_landing.controllers.environment import Wind
from rocket_landing.controllers.mpc import MpcWeights
from rocket_landing.params import VehicleParams

# Production MPC call shape (step 47/6.11 hard terminal constraint +
# shrinking horizon) - the SAME kwargs used everywhere else results are
# reported for the thesis (experiment_b.py, experiment_qv_sweep.py).
# The old bare run_mpc(state0, params, weights) default (N=30, no
# shrink_horizon_to/eps_r/eps_v) is the pre-step-47 "crashes at 49 m/s"
# config - keeping that as Experiment A's comparison point was stale
# and no longer representative of "current" MPC (step 54 thesis audit).
_MPC_KWARGS = dict(N=240, dt=0.1, shrink_horizon_to=10, eps_r=2.0, eps_v=0.15)


def experiment_a():
    """
    Experiment A: nominal, three-way comparison of PID / analytic
    guidance / MPC on the SAME standardized starting scenario (step 40)
    - same vehicle parameters, same starting state, same landing
    target, no disturbances yet (wind/model-mismatch are later
    experiments). MPC uses the production hard-terminal-constraint +
    shrinking-horizon config (step 47), not the untuned step-32
    placeholder.

    Prints a small table and returns (summary_pid, summary_guidance,
    summary_mpc) so a later step (or the thesis chapter 8.1 text) can
    reuse the numbers without re-running the simulation.
    """
    params = VehicleParams()
    weights = MpcWeights()
    state0 = nominal_scenario()

    _, _, summary_pid = run_pid(state0, params)
    _, _, summary_guidance = run_guidance(state0, params)
    _, _, summary_mpc = run_mpc(state0, params, weights, **_MPC_KWARGS)

    print(f"{'Metric':<28}{'PID':>14}{'Guidance':>14}{'MPC':>14}")
    print("-" * 70)
    print(f"{'Flight time [s]':<28}{summary_pid['flight_time_s']:>14.2f}"
          f"{summary_guidance['flight_time_s']:>14.2f}"
          f"{summary_mpc['flight_time_s']:>14.2f}")
    print(f"{'Position error [m]':<28}{summary_pid['position_error_m']:>14.2f}"
          f"{summary_guidance['position_error_m']:>14.2f}"
          f"{summary_mpc['position_error_m']:>14.2f}")
    print(f"{'Touchdown speed [m/s]':<28}{summary_pid['touchdown_speed_mps']:>14.2f}"
          f"{summary_guidance['touchdown_speed_mps']:>14.2f}"
          f"{summary_mpc['touchdown_speed_mps']:>14.2f}")
    print(f"{'Fuel used [kg]':<28}{summary_pid['fuel_used_kg']:>14.2f}"
          f"{summary_guidance['fuel_used_kg']:>14.2f}"
          f"{summary_mpc['fuel_used_kg']:>14.2f}")
    print(f"{'Solver failures':<28}{'n/a':>14}{'n/a':>14}{summary_mpc['solver_failures']:>14}")
    print(f"{'Avg. IPOPT iterations':<28}{'n/a':>14}{'n/a':>14}{summary_mpc['avg_iterations']:>14.1f}")

    return summary_pid, summary_guidance, summary_mpc

def experiment_a_wind():
    """
    Repeats Experiment A (step 42) with a constant horizontal crosswind
    disturbance (step 43) - same standardized scenario, same three
    controllers, but now the REAL simulator experiences a sideways
    acceleration disturbance that NONE of the controllers' internal
    models know about in advance.
    """
    params = VehicleParams()
    weights = MpcWeights()
    state0 = nominal_scenario()
    wind = Wind(ax=0.3, ay=0.0)

    _, _, pid_no_wind = run_pid(state0, params)
    _, _, pid_wind = run_pid(state0, params, wind=wind)
    _, _, guidance_no_wind = run_guidance(state0, params)
    _, _, guidance_wind = run_guidance(state0, params, wind=wind)
    _, _, mpc_no_wind = run_mpc(state0, params, weights, **_MPC_KWARGS)
    _, _, mpc_wind = run_mpc(state0, params, weights, wind=wind, **_MPC_KWARGS)

    print(f"{'Metric':<24}{'PID (no wind)':>15}{'PID (wind)':>15}"
          f"{'Guid. (no wind)':>16}{'Guid. (wind)':>16}"
          f"{'MPC (no wind)':>15}{'MPC (wind)':>15}")
    for key, label in (("position_error_m", "Position error [m]"),
                       ("touchdown_speed_mps", "Touchdown speed [m/s"),
                       ("fuel_used_kg", "Fuel used [kg]")):
        print(f"{label:<24}{pid_no_wind[key]:>15.2f}{pid_wind[key]:>15.2f}"
              f"{guidance_no_wind[key]:>16.2f}{guidance_wind[key]:>16.2f}"
              f"{mpc_no_wind[key]:>15.2f}{mpc_wind[key]:>15.2f}")

    return pid_no_wind, pid_wind, guidance_no_wind, guidance_wind, mpc_no_wind, mpc_wind