import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

from experiments.runners import run_pid, run_guidance, run_mpc
from rocket_landing.controllers.mpc import MpcWeights
from rocket_landing.params import VehicleParams


def _state0_for(r0, vz0, params):
    """
    Builds a 9-element start state for one grid point: x0=r0, y0=0.5*r0
    (same ratio as nominal_scenario()), z0=500, falling at vz0, alpha
    and beta both 0. Keeps the grid 2D (r0 x vz0) and plottable as a
    simple heatmap instead of needing a 3D (x0, y0, z0) grid.
    """
    return np.array([r0, 0.5 * r0, 500.0, 0.0, 0.0, vz0, params.initial_mass, 0.0, 0.0])


def _meets_soft_landing_bar(summary):
    return (bool(summary["landed"])
            and summary["position_error_m"] <= 2.0
            and summary["touchdown_speed_mps"] <= 1.0)

def _run_one_point(r0, vz0):
    """
    Runs one (r0, vz0) grid point's PID + Guidance + MPC flight, fully
    self-contained (builds its own VehicleParams()/MpcWeights()) so it
    can be sent to a separate worker process - same pattern as
    experiment_e.py's _run_one_trial(). Has to be a top-level function,
    not a closure, for ProcessPoolExecutor to pickle it.
    """
    params = VehicleParams()
    weights = MpcWeights()
    state0 = _state0_for(r0, vz0, params)

    _, _, pid_summary = run_pid(state0, params)
    _, _, guidance_summary = run_guidance(state0, params)

    t0 = time.perf_counter()
    _, _, mpc_summary = run_mpc(
        state0, params, weights, N=240, dt=0.1,
        shrink_horizon_to=10, eps_r=2.0, eps_v=0.15
    )
    wall_time_s = time.perf_counter() - t0

    return (r0, vz0, pid_summary, guidance_summary, mpc_summary, wall_time_s)


def run_initial_condition_grid(r0_values, vz0_values, max_workers=None):
    """
    Runs PID, the closed-form Guidance controller, and the guided-
    descent MPC config across every (r0, vz0) combination, classifying
    each against the soft-landing bar. r0_values must not include 0.0
    (hits an NLP degeneracy: at r0=0 there's no horizontal error to
    correct, which some solves treat as already-satisfied and skip
    refining).

    Runs one process per grid point (mirrors experiment_e.py's Monte
    Carlo runner) - each MPC closed-loop solve takes minutes, so a
    16-point grid run sequentially would take hours; in parallel across
    the available cores, it's bounded by the single slowest point.
    """
    assert 0.0 not in r0_values, "r0=0 hits the NLP degeneracy - exclude it"

    points = [(r0, vz0) for r0 in r0_values for vz0 in vz0_values]
    if max_workers is None:
        max_workers = min(len(points), os.cpu_count() or 4)

    results = {"pid": {}, "guidance": {}, "mpc": {}}
    with ProcessPoolExecutor(max_workers=max_workers) as pool:
        futures = {pool.submit(_run_one_point, r0, vz0): (r0, vz0) for r0, vz0 in points}
        for future in as_completed(futures):
            r0, vz0, pid_summary, guidance_summary, mpc_summary, wall_time_s = future.result()

            results["pid"][(r0, vz0)] = {
                "ok": _meets_soft_landing_bar(pid_summary),
                "summary": pid_summary
            }
            results["guidance"][(r0, vz0)] = {
                "ok": _meets_soft_landing_bar(guidance_summary),
                "summary": guidance_summary
            }
            results["mpc"][(r0, vz0)] = {
                "ok": _meets_soft_landing_bar(mpc_summary),
                "summary": mpc_summary,
                "wall_time_s": wall_time_s
            }

            print("r0=%6.1f vz0=%6.1f | PID ok=%-5s pos=%7.2f touch=%6.2f | "
                  "Guid ok=%-5s pos=%7.3f touch=%6.3f | "
                  "MPC ok=%-5s pos=%7.3f touch=%6.3f fails=%d (%.1fs)" % (
                      r0, vz0,
                      results["pid"][(r0, vz0)]["ok"], pid_summary["position_error_m"], pid_summary["touchdown_speed_mps"],
                      results["guidance"][(r0, vz0)]["ok"], guidance_summary["position_error_m"], guidance_summary["touchdown_speed_mps"],
                      results["mpc"][(r0, vz0)]["ok"], mpc_summary["position_error_m"], mpc_summary["touchdown_speed_mps"],
                      mpc_summary["solver_failures"], wall_time_s))

    return results

def plot_success_failure_map(results, r0_values, vz0_values, save_path="expreriment_b_map.png"):
    """
    Three side-by-side grids (PID, Guidance, MPC): green/"OK" vs
    red/"FAIL" per (r0, vz0) point. Status color always paired with a
    text label, per the dataviz skill's rule that a status color never
    carries meaning alone.
    """
    GOOD = "#0ca30c"
    CRITICAL = '#d03b3b'
    cmap = ListedColormap([CRITICAL, GOOD])

    fig, axes = plt.subplots(1, 3, figsize=(15, 5), sharey=True, facecolor="#fcfcfb")
    for ax, key, title in ((axes[0], "pid", "PID"), (axes[1], "guidance", "Guidance (ZEM/ZEV)"), (axes[2], "mpc", "MPC (guided descent)")):
        grid = np.array([[1.0 if results[key][(r0, vz0)]["ok"] else 0.0
                          for r0 in r0_values] for vz0 in vz0_values])
        ax.imshow(grid, cmap=cmap, vmin=0, vmax=1, aspect="auto", origin="lower")
        for yi in range(len(vz0_values)):
            for xi in range(len(r0_values)):
                ax.text(xi, yi, "OK" if grid[yi, xi] else "FAIL",
                        ha="center", va="center", color="#0b0b0b", fontsize=9)
        ax.set_xticks(range(len(r0_values)), [f"{r0:.0f}" for r0 in r0_values])
        ax.set_yticks(range(len(vz0_values)), [f"{vz0:.0f}" for vz0 in vz0_values])
        ax.set_xlabel("r0 [m] (lateral offset)")
        ax.set_title(title)
    axes[0].set_ylabel("vz0 [m/s] (initial fall speed)")
    fig.suptitle("Experiment B: soft-landing success/failure (pos<=2m, speed<=1m/s)")
    fig.tight_layout()
    fig.savefig(save_path, dpi=150)
    print(f"Saved map to {save_path}")


def experiment_b_grid_map():
    # r0=0 deliberately excluded (see the degeneracy note above). Grid
    # kept modest (16 points x 3 controllers = 48 runs); widen once you
    # know how long the default grid takes on your machine.
    r0_values = [10.0, 75.0, 150.0, 200.0]
    vz0_values = [-30.0, -45.0, -60.0, -80.0]

    results = run_initial_condition_grid(r0_values, vz0_values)
    plot_success_failure_map(results, r0_values, vz0_values)
    return results
