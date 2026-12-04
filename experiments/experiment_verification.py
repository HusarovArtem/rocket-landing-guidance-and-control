import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np

from experiments.experiment_b import _state0_for
from experiments.runners import nominal_scenario
from rocket_landing.controllers.mpc import MpcWeights, simulate_mpc
from rocket_landing.controllers.pid import PIDController
from rocket_landing.metrics import landing_summary
from rocket_landing.params import VehicleParams
from rocket_landing.reference import LandingTarget
from rocket_landing.simulation import simulate_guidance, simulate_pid
from rocket_landing.verification import audit_trajectory, total_violations

# 3 representative scenarios: the standard nominal case, the vz0=-30
# "hover trap" point that step 51's predecessor (the 2026-12-03 Qv fix)
# just rescued, and the hardest known corner (far + fast) that is
# deliberately left failing - together they span "everything's fine",
# "recently fixed, numerically delicate", and "known worst case".
SCENARIOS = {
    "nominal": nominal_scenario(),
    "r0=10,vz0=-30": _state0_for(10.0, -30.0, VehicleParams()),
    "r0=200,vz0=-80": _state0_for(200.0, -80.0, VehicleParams()),
}


def _run_pid_trajectory(state0, params, dt):
    pid_vz = PIDController(kp=1500.0, ki=50.0, kd=800.0)
    pid_x = PIDController(kp=500.0, ki=0.0, kd=2000.0)
    pid_y = PIDController(kp=500.0, ki=0.0, kd=2000.0)
    times, states = simulate_pid(state0, pid_vz, pid_x, pid_y, params, dt)
    return times, states, None


def _run_guidance_trajectory(state0, params, dt):
    times, states = simulate_guidance(state0, params, dt)
    return times, states, None


def _run_mpc_trajectory(state0, params, dt, N, shrink_horizon_to):
    weights = MpcWeights()
    target = LandingTarget()
    times, states, controls, _, _, _ = simulate_mpc(
        state0, params, weights, target, N, dt,
        shrink_horizon_to=shrink_horizon_to, eps_r=2.0, eps_v=0.15
    )
    return times, states, controls


def _audit_one(controller, label, dt, N=240, shrink_horizon_to=10):
    """Top-level (picklable) worker: runs one (controller, scenario) trajectory and audits it."""
    params = VehicleParams()
    state0 = SCENARIOS[label]

    t0 = time.perf_counter()
    if controller == "pid":
        times, states, controls = _run_pid_trajectory(state0, params, dt)
    elif controller == "guidance":
        times, states, controls = _run_guidance_trajectory(state0, params, dt)
    elif controller == "mpc":
        times, states, controls = _run_mpc_trajectory(state0, params, dt, N, shrink_horizon_to)
    else:
        raise ValueError(controller)
    wall_time_s = time.perf_counter() - t0

    report = audit_trajectory(times, states, params, controls, label=f"{controller}/{label}")
    report["controller"] = controller
    report["wall_time_s"] = wall_time_s
    report["dt"] = dt

    summary = landing_summary(times, states, LandingTarget(), state0[6])
    report["position_error_m"] = summary["position_error_m"]
    report["touchdown_speed_mps"] = summary["touchdown_speed_mps"]
    report["fuel_used_kg"] = summary["fuel_used_kg"]
    report["landed"] = summary["landed"]
    return report


def run_constraint_audit(max_workers=None):
    """
    Stage 51a: runs PID + Guidance + MPC on the 3 SCENARIOS above with
    each controller's normal production dt (PID/Guidance 0.05s, MPC
    0.1s/N=240/shrink_horizon_to=10 - same as experiments/experiment_b.py),
    then independently audits every hard physical bound on the logged
    trajectory via audit_trajectory(). Expected result: zero violations
    everywhere - clamp_control()/clamp_state_angles() already enforce
    every one of these bounds BEFORE integration, so this is a
    from-scratch, independent re-check that they actually do, not a
    search for new bugs.
    """
    jobs = []
    for label in SCENARIOS:
        jobs.append(("pid", label, 0.05, None, None))
        jobs.append(("guidance", label, 0.05, None, None))
        jobs.append(("mpc", label, 0.1, 240, 10))

    if max_workers is None:
        max_workers = min(len(jobs), os.cpu_count() or 4)

    reports = []
    with ProcessPoolExecutor(max_workers=max_workers) as pool:
        futures = [pool.submit(_audit_one, controller, label, dt, N, shrink)
                   for controller, label, dt, N, shrink in jobs]
        for future in as_completed(futures):
            report = future.result()
            reports.append(report)
            print("%-10s %-16s | violations: thrust=%d tilt_rate=%d mass=%d "
                  "tilt_angle=%d altitude=%d | touchdown_overshoot=%.2e m "
                  "mass_undershoot=%.2e kg (%.1fs)" % (
                      report["controller"], report["label"].split("/")[-1],
                      report["thrust_violations"], report["tilt_rate_violations"],
                      report["mass_violations"], report["tilt_angle_violations"],
                      report["altitude_violations"], report["touchdown_overshoot_m"],
                      report["final_step_mass_undershoot_kg"], report["wall_time_s"]))
            if "thrust_reconstruction_max_error_n" in report:
                print("  (MPC cross-check: thrust reconstruction error=%.2e N, "
                      "alpha_rate=%.2e rad/s, beta_rate=%.2e rad/s)" % (
                          report["thrust_reconstruction_max_error_n"],
                          report["alpha_rate_reconstruction_max_error_rad_s"],
                          report["beta_rate_reconstruction_max_error_rad_s"]))

    total = sum(total_violations(r) for r in reports)
    print("\n=== Constraint audit: %d total violations across %d runs ===" % (total, len(reports)))
    return reports


def _dt_sensitivity_job(controller, label, dt):
    """Scales N/shrink_horizon_to with dt for MPC to hold the physical horizon duration (~24s) and minimum shrink floor (~1s) constant."""
    if controller == "mpc":
        N = round(24.0 / dt)
        shrink_horizon_to = max(1, round(1.0 / dt))
        return _audit_one(controller, label, dt, N, shrink_horizon_to)
    return _audit_one(controller, label, dt)


def run_timestep_sensitivity(max_workers=None):
    """
    Stage 51b: re-runs the nominal scenario at 3 different step sizes
    per controller and compares outcome metrics - if results barely
    move, the chosen production dt (0.05s PID/Guidance, 0.1s MPC) is
    fine enough that results aren't an artifact of discretization. For
    MPC, dt also sets the NLP's own horizon discretization (not just
    the real-trajectory integration step), so N and shrink_horizon_to
    are scaled inversely with dt to keep the physical horizon duration
    (~24s) and shrinking floor (~1s) fixed - isolating step-size
    fineness from a change in how far ahead the controller plans.
    """
    jobs = (
        [("pid", "nominal", dt) for dt in (0.025, 0.05, 0.1)]
        + [("guidance", "nominal", dt) for dt in (0.025, 0.05, 0.1)]
        + [("mpc", "nominal", dt) for dt in (0.05, 0.1, 0.2)]
    )

    if max_workers is None:
        max_workers = min(len(jobs), os.cpu_count() or 4)

    results = []
    with ProcessPoolExecutor(max_workers=max_workers) as pool:
        futures = [pool.submit(_dt_sensitivity_job, controller, label, dt) for controller, label, dt in jobs]
        for future in as_completed(futures):
            results.append(future.result())

    print("\n=== Timestep sensitivity (nominal scenario) ===")
    print("%-10s %8s %14s %16s %12s %10s" % (
        "controller", "dt", "pos_err_m", "touchdown_mps", "fuel_kg", "wall_s"))
    for r in sorted(results, key=lambda r: (r["controller"], r["dt"])):
        print("%-10s %8.3f %14.4f %16.4f %12.2f %10.1f" % (
            r["controller"], r["dt"], r["position_error_m"], r["touchdown_speed_mps"],
            r["fuel_used_kg"], r["wall_time_s"]))
    return results


def experiment_verification_step51():
    audit_reports = run_constraint_audit()
    sensitivity_results = run_timestep_sensitivity()
    return audit_reports, sensitivity_results


if __name__ == "__main__":
    experiment_verification_step51()
