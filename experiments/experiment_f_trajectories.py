import matplotlib.pyplot as plt
import numpy as np
from matplotlib import cm
from matplotlib.colors import Normalize

from experiments.experiment_b import _state0_for
from experiments.runners import nominal_scenario, run_guidance, run_mpc, run_pid
from rocket_landing.controllers.mpc import MpcWeights
from rocket_landing.params import VehicleParams
from rocket_landing.reference import LandingTarget

# Fixed, non-cycled per-controller color convention (dataviz skill's
# palette.md, categorical slots 1/2/3) - used in every figure in this
# file, worst-to-best left to right (PID -> MPC -> Guidance), matching
# every ranked metric in the thesis (grid/Monte Carlo success rates).
# Do not invent a 4th scheme in a future figure - reuse this mapping.
COLORS = {"PID": "#257de0", "MPC": "#f47230", "Guidance": "#00b894"}

# Same production MPC call shape used everywhere else results are
# reported for the thesis (experiment_a.py, experiment_b.py,
# experiment_qv_sweep.py).
_MPC_KWARGS = dict(N=240, dt=0.1, shrink_horizon_to=10, eps_r=2.0, eps_v=0.15)


def plot_three_way_comparison(save_path_3d="experiment_f_three_way_3d.png",
                               save_path_height="experiment_f_three_way_height.png"):
    """
    Runs PID, MPC and the analytic Guidance controller on the same
    standardized nominal_scenario() and plots their trajectories side
    by side (3D, one panel per controller, PID-MPC-Guidance left to
    right) plus overlaid (height vs time, all 3 on one axes) - the
    production-config "hero" comparison figure for the results
    chapter, using the project's fixed per-controller colors so these
    and the existing grid/scatter plots read as one consistent
    palette.
    """
    params = VehicleParams()
    weights = MpcWeights()
    target = LandingTarget()
    state0 = nominal_scenario()

    pid_times, pid_states, pid_summary = run_pid(state0, params)
    mpc_times, mpc_states, mpc_summary = run_mpc(state0, params, weights, **_MPC_KWARGS)
    guidance_times, guidance_states, guidance_summary = run_guidance(state0, params)

    runs = (
        ("PID", pid_times, pid_states, pid_summary),
        ("MPC", mpc_times, mpc_states, mpc_summary),
        ("Guidance", guidance_times, guidance_states, guidance_summary),
    )

    # Shared axis limits across all 3 panels, computed from all 3
    # trajectories first, so the eye compares "how much did it
    # overshoot/correct" visually instead of reading differently
    # scaled axes per panel.
    all_x = np.concatenate([states[:, 0] for _, _, states, _ in runs])
    all_y = np.concatenate([states[:, 1] for _, _, states, _ in runs])
    all_z = np.concatenate([states[:, 2] for _, _, states, _ in runs])
    xlim = (min(all_x.min(), 0.0), max(all_x.max(), 0.0))
    ylim = (min(all_y.min(), 0.0), max(all_y.max(), 0.0))
    zlim = (0.0, all_z.max())

    fig = plt.figure(figsize=(18, 6), facecolor="#fcfcfb")
    axes = [fig.add_subplot(1, 3, i + 1, projection="3d") for i in range(3)]
    for ax, (name, _, states, _) in zip(axes, runs):
        x, y, z = states[:, 0], states[:, 1], states[:, 2]
        color = COLORS[name]
        ax.plot(x, y, z, color=color, linewidth=2)
        ax.scatter(x[0], y[0], z[0], color="green", s=60)
        ax.scatter(x[-1], y[-1], z[-1], color="red", s=60)
        ax.scatter(target.position[0], target.position[1], target.position[2],
                   color="black", marker="x", s=80)
        ax.set_xlim(xlim)
        ax.set_ylim(ylim)
        ax.set_zlim(zlim)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_zlabel("z (height) [m]")
        ax.set_title(name)

    handles = [plt.Line2D([0], [0], color=COLORS[name], lw=2, label=name)
               for name, _, _, _ in runs]
    fig.suptitle("Experiment F: PID vs MPC vs Guidance, nominal scenario - 3D trajectories", y=0.98)
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 0.90), ncol=3)
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.86))
    fig.savefig(save_path_3d, dpi=150)
    print(f"Saved 3D comparison to {save_path_3d}")

    fig2, ax2 = plt.subplots(figsize=(8, 5), facecolor="#fcfcfb")
    for name, times, states, _ in runs:
        ax2.plot(times, states[:, 2], color=COLORS[name], linewidth=2, label=name)
    ax2.axhline(0.0, color="#888888", linestyle="--", linewidth=1)
    ax2.set_xlabel("time [s]")
    ax2.set_ylabel("height z [m]")
    ax2.set_title("Experiment F: height vs time, PID vs MPC vs Guidance")
    ax2.legend()
    fig2.tight_layout()
    fig2.savefig(save_path_height, dpi=150)
    print(f"Saved height-vs-time comparison to {save_path_height}")

    for name, _, _, summary in runs:
        print(f"{name}: {summary}")

    return pid_summary, mpc_summary, guidance_summary


def plot_guidance_trajectory_fan(save_path="experiment_f_guidance_fan.png", n_points=6):
    """
    Several Guidance trajectories from different Experiment B grid
    points overlaid in one 3D plot - the "hero" visual for the
    controller that is numerically the strongest (16/16 grid, 20/20
    Monte Carlo) but has had the least visual presence in the thesis
    so far. Color is a sequential colormap keyed to the initial
    lateral offset r0 (a magnitude, not an identity - only one
    controller appears in this plot, so no categorical hue is needed
    here), per the dataviz skill's color-formula rule.
    """
    params = VehicleParams()
    target = LandingTarget()

    # Spans the full Experiment B grid range via the same _state0_for()
    # helper (no duplicated state-vector construction): r0 and vz0
    # both swept evenly from the easy corner (10m, -30 m/s) to the
    # hard corner (200m, -80 m/s), so every one of the n_points starts
    # gets its own distinct r0 - and therefore its own distinct color -
    # instead of two points accidentally sharing a grid r0 value.
    r0_values = np.linspace(10.0, 200.0, n_points)
    vz0_values = np.linspace(-30.0, -80.0, n_points)
    points = list(zip(r0_values, vz0_values))

    r0_values = [r0 for r0, _ in points]
    norm = Normalize(vmin=min(r0_values), vmax=max(r0_values))
    cmap = cm.viridis

    fig = plt.figure(figsize=(8, 8), facecolor="#fcfcfb")
    ax = fig.add_subplot(111, projection="3d")

    for r0, vz0 in points:
        state0 = _state0_for(r0, vz0, params)
        _, states, _ = run_guidance(state0, params)
        x, y, z = states[:, 0], states[:, 1], states[:, 2]
        color = cmap(norm(r0))
        ax.plot(x, y, z, color=color, linewidth=2)
        ax.scatter(x[0], y[0], z[0], color=color, s=30)

    ax.scatter(target.position[0], target.position[1], target.position[2],
               color="black", marker="x", s=80, label="pad (target)")

    mappable = cm.ScalarMappable(norm=norm, cmap=cmap)
    mappable.set_array(r0_values)
    fig.colorbar(mappable, ax=ax, shrink=0.6, label="initial lateral offset r0 [m]")

    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z (height) [m]")
    ax.set_title(f"Experiment F: Guidance trajectory fan ({len(points)} starts)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(save_path, dpi=150)
    print(f"Saved Guidance trajectory fan to {save_path}")


if __name__ == "__main__":
    plot_three_way_comparison()
    plot_guidance_trajectory_fan()
