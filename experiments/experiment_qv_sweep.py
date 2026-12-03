import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np

from experiments.experiment_b import _meets_soft_landing_bar, _state0_for
from experiments.runners import nominal_scenario, run_mpc
from rocket_landing.controllers.mpc import MpcWeights
from rocket_landing.params import VehicleParams

VZ0_GRID_POINTS = [(10.0, -30.0), (75.0, -30.0), (150.0, -30.0), (200.0, -30.0)]


def _run_one(qv, label, state0):
    """
    Runs one (Qv, scenario) MPC flight. Top-level function (not a
    closure) so ProcessPoolExecutor can pickle it - same pattern as
    experiment_b.py's _run_one_point().
    """
    params = VehicleParams()
    weights = MpcWeights()
    weights.Qv = qv

    t0 = time.perf_counter()
    _, _, summary = run_mpc(
        state0, params, weights, N=240, dt=0.1,
        shrink_horizon_to=10, eps_r=2.0, eps_v=0.15
    )
    wall_time_s = time.perf_counter() - t0

    return (qv, label, summary, wall_time_s)


def run_qv_sweep(qv_values, max_workers=None):
    """
    Runs MPC (only) across every (Qv, scenario) combination, where
    scenario = the 4 vz0=-30 grid points that regressed from step-46's
    7/16 down to 5/16, PLUS nominal_scenario() as a fixed regression
    guard - nominal_scenario() is the exact case that originally forced
    Qv from 1.0 to 7.0 (fixed a 1.163->0.915 m/s touchdown-speed miss),
    so any Qv candidate that breaks it again is disqualified regardless
    of how well it does on vz0=-30.
    """
    scenarios = [(r0, vz0, f"r0={r0:.0f},vz0={vz0:.0f}", _state0_for(r0, vz0, VehicleParams()))
                 for r0, vz0 in VZ0_GRID_POINTS]
    scenarios.append((None, None, "nominal", nominal_scenario()))

    jobs = [(qv, label, state0) for qv in qv_values for (_, _, label, state0) in scenarios]

    if max_workers is None:
        max_workers = min(len(jobs), os.cpu_count() or 4)

    results = {}
    with ProcessPoolExecutor(max_workers=max_workers) as pool:
        futures = {pool.submit(_run_one, qv, label, state0): (qv, label) for qv, label, state0 in jobs}
        for future in as_completed(futures):
            qv, label, summary, wall_time_s = future.result()
            ok = _meets_soft_landing_bar(summary)
            results[(qv, label)] = {"ok": ok, "summary": summary, "wall_time_s": wall_time_s}

            print("Qv=%5.1f %-16s | ok=%-5s landed=%-5s pos=%7.3f touch=%6.3f fails=%d (%.1fs)" % (
                qv, label, ok, summary["landed"], summary["position_error_m"],
                summary["touchdown_speed_mps"], summary["solver_failures"], wall_time_s))

    return results


def print_sweep_summary(results, qv_values):
    print("\n=== Qv sweep summary ===")
    labels = [f"r0={r0:.0f},vz0={vz0:.0f}" for r0, vz0 in VZ0_GRID_POINTS] + ["nominal"]
    header = "%-8s" + " %-14s" * len(labels)
    print(header % tuple(["Qv"] + labels))
    for qv in qv_values:
        row = [f"{qv:.1f}"]
        for label in labels:
            r = results[(qv, label)]
            row.append("OK" if r["ok"] else f"FAIL({r['summary']['touchdown_speed_mps']:.2f})")
        print(header % tuple(row))


def experiment_qv_sweep_coarse():
    qv_values = [1.0, 3.0, 5.0, 7.0]
    results = run_qv_sweep(qv_values)
    print_sweep_summary(results, qv_values)
    return results


def experiment_qv_sweep_fine():
    """
    Stage 1b: bisect around Qv=5.0, the coarse-sweep winner (3/4 vz0=-30
    points + nominal all passing).
    """
    qv_values = [4.0, 4.5, 5.0, 5.5, 6.0]
    results = run_qv_sweep(qv_values)
    print_sweep_summary(results, qv_values)
    return results


if __name__ == "__main__":
    experiment_qv_sweep_fine()
