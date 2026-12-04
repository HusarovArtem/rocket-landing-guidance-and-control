import matplotlib.pyplot as plt
import numpy as np

from experiments.experiment_a import experiment_a_wind
from experiments.experiment_b import run_initial_condition_grid
from experiments.experiment_c import experiment_c_initial_error, experiment_c_model_mismatch
from experiments.experiment_e import run_monte_carlo_trials
from experiments.experiment_f_trajectories import COLORS, _MPC_KWARGS
from experiments.runners import nominal_scenario, run_guidance, run_mpc, run_pid
from rocket_landing.controllers.mpc import MpcWeights
from rocket_landing.params import VehicleParams

# Same (r0, vz0) grid as experiment_b.py's own experiment_b_grid_map() and
# the same Monte Carlo seed as experiment_e.py's own experiment_e_monte_carlo()
# - re-running both here (rather than hardcoding the thesis's already-printed
# numbers) means these figures can never silently drift from the real code.
_GRID_R0 = [10.0, 75.0, 150.0, 200.0]
_GRID_VZ0 = [-30.0, -45.0, -60.0, -80.0]

# Worst-to-best left-to-right order used in every multi-controller figure in
# this project (see experiment_f_trajectories.py's COLORS comment) - kept
# here too so bar/label order matches the rest of the thesis's figures.
_ORDER = ("pid", "mpc", "guidance")
_LABELS = {"pid": "PID", "mpc": "MPC", "guidance": "Guidance"}


def plot_success_rate_bars(grid_results=None, mc_trials=None,
                            save_path="experiment_g_success_rate.png"):
    """
    Grid (16 points) and Monte Carlo (20 trials) success rate, per
    controller, as one grouped bar chart - the single figure that
    answers "which controller actually works" at a glance, instead of
    making the reader cross-reference two separate tables
    (rozdzial_09_10_11_dodatki_szkielet.md 9.2/9.5) to see the same
    PID-fails-everywhere / Guidance-never-fails / MPC-in-between pattern
    repeat on both test designs.
    """
    if grid_results is None:
        grid_results = run_initial_condition_grid(_GRID_R0, _GRID_VZ0)
    if mc_trials is None:
        mc_trials = run_monte_carlo_trials()

    n_grid = len(_GRID_R0) * len(_GRID_VZ0)
    n_mc = len(mc_trials)

    grid_counts = {c: sum(1 for v in grid_results[c].values() if v["ok"]) for c in _ORDER}
    mc_counts = {c: sum(1 for t in mc_trials if t[f"{c}_ok"]) for c in _ORDER}

    fig, ax = plt.subplots(figsize=(8, 5.5), facecolor="#fcfcfb")
    group_x = np.array([0.0, 1.0])
    bar_width = 0.22
    offsets = np.array([-1.0, 0.0, 1.0]) * bar_width

    for offset, controller in zip(offsets, _ORDER):
        grid_pct = 100.0 * grid_counts[controller] / n_grid
        mc_pct = 100.0 * mc_counts[controller] / n_mc
        heights = [grid_pct, mc_pct]
        xs = group_x + offset
        bars = ax.bar(xs, heights, width=bar_width, color=COLORS[_LABELS[controller]],
                       label=_LABELS[controller])
        counts = [grid_counts[controller], mc_counts[controller]]
        totals = [n_grid, n_mc]
        for bar, count, total in zip(bars, counts, totals):
            ax.text(bar.get_x() + bar.get_width() / 2.0, bar.get_height() + 2.0,
                    f"{count}/{total}", ha="center", va="bottom", fontsize=9)

    ax.set_xticks(group_x, ["Siatka\n16 punktow", "Monte Carlo\n20 prob"])
    ax.set_ylabel("Wskaznik sukcesu [%]")
    ax.set_ylim(0, 108)
    ax.set_title("Wskaznik sukcesu wedlug kontrolera: siatka vs. Monte Carlo")
    ax.spines[["top", "right"]].set_visible(False)
    ax.yaxis.grid(True, color="#dddddd", linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)
    ax.legend(loc="upper left", bbox_to_anchor=(1.0, 1.0))
    fig.tight_layout()
    fig.savefig(save_path, dpi=150)
    print(f"Saved success-rate bar chart to {save_path}")
    return grid_counts, mc_counts


def plot_fuel_vs_robustness(mc_trials=None, save_path="experiment_g_fuel_vs_robustness.png"):
    """
    One point per controller: x = Monte Carlo success rate (the more
    statistically meaningful of the two robustness measures, 20 random
    trials rather than a fixed grid), y = fuel used on the nominal
    scenario. Puts the thesis's own conclusion - "Guidance's robustness
    costs the most fuel, MPC is a middle ground, PID is cheap but
    doesn't work" - on one chart instead of in prose.
    """
    if mc_trials is None:
        mc_trials = run_monte_carlo_trials()
    n_mc = len(mc_trials)
    mc_pct = {c: 100.0 * sum(1 for t in mc_trials if t[f"{c}_ok"]) / n_mc for c in _ORDER}

    params = VehicleParams()
    weights = MpcWeights()
    state0 = nominal_scenario()
    _, _, pid_summary = run_pid(state0, params)
    _, _, mpc_summary = run_mpc(state0, params, weights, **_MPC_KWARGS)
    _, _, guidance_summary = run_guidance(state0, params)
    fuel = {"pid": pid_summary["fuel_used_kg"], "mpc": mpc_summary["fuel_used_kg"],
            "guidance": guidance_summary["fuel_used_kg"]}

    fig, ax = plt.subplots(figsize=(7, 5.5), facecolor="#fcfcfb")
    for controller in _ORDER:
        label = _LABELS[controller]
        x, y = mc_pct[controller], fuel[controller]
        ax.scatter(x, y, color=COLORS[label], s=120, zorder=3)
        ax.annotate(label, (x, y), textcoords="offset points", xytext=(8, 6), fontsize=10)

    ax.set_xlabel("Wskaznik sukcesu, 20 prob Monte Carlo [%]")
    ax.set_ylabel("Zuzycie paliwa, scenariusz nominalny [kg]")
    ax.set_xlim(-5, 105)
    ax.set_title("Kompromis paliwo vs. odpornosc")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(True, color="#dddddd", linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(save_path, dpi=150)
    print(f"Saved fuel-vs-robustness scatter to {save_path}")
    return mc_pct, fuel


def plot_disturbance_comparison(save_path="experiment_g_disturbance_comparison.png"):
    """
    Position error under each of the 3 disturbances already measured
    in Experiment A/C (wind, initial-condition error, engine-model
    mismatch), one grouped bar chart instead of 3 separate tables - the
    2m soft-landing threshold line makes "which disturbance actually
    breaks which controller" visible at a glance.
    """
    _, pid_wind, _, _, _, mpc_wind = experiment_a_wind()
    pid_ic, pid_ic_err, guidance_ic, guidance_ic_err, mpc_ic, mpc_ic_err = experiment_c_initial_error()
    pid_mismatch, guidance_mismatch, mpc_mismatch = experiment_c_model_mismatch()

    # experiment_a_wind() doesn't return the Guidance-under-wind summary
    # by position (only pid/guidance/mpc no-wind/wind pairs) - re-derive
    # it the same way the other two groups do, for a consistent 3-bar group.
    from rocket_landing.controllers.environment import Wind
    params = VehicleParams()
    state0 = nominal_scenario()
    _, _, guidance_wind = run_guidance(state0, params, wind=Wind(ax=0.3, ay=0.0))

    groups = {
        "Wiatr boczny": {"pid": pid_wind["position_error_m"],
                         "mpc": mpc_wind["position_error_m"],
                         "guidance": guidance_wind["position_error_m"]},
        "Blad warunkow\npoczatkowych": {"pid": pid_ic_err["position_error_m"],
                                        "mpc": mpc_ic_err["position_error_m"],
                                        "guidance": guidance_ic_err["position_error_m"]},
        "Niezgodnosc\nmodelu silnika": {"pid": pid_mismatch["position_error_m"],
                                        "mpc": mpc_mismatch["position_error_m"],
                                        "guidance": guidance_mismatch["position_error_m"]},
    }
    group_names = list(groups.keys())

    fig, ax = plt.subplots(figsize=(8.5, 5.5), facecolor="#fcfcfb")
    group_x = np.arange(len(group_names), dtype=float)
    bar_width = 0.22
    offsets = np.array([-1.0, 0.0, 1.0]) * bar_width

    for offset, controller in zip(offsets, _ORDER):
        label = _LABELS[controller]
        heights = [groups[g][controller] for g in group_names]
        ax.bar(group_x + offset, heights, width=bar_width, color=COLORS[label], label=label)

    ax.axhline(2.0, color="#888888", linestyle="--", linewidth=1.2,
               label="prog miekkiego ladowania (2 m)")
    ax.set_xticks(group_x, group_names)
    ax.set_ylabel("Blad pozycji [m]")
    ax.set_title("Blad pozycji pod wplywem zaklocen")
    ax.spines[["top", "right"]].set_visible(False)
    ax.yaxis.grid(True, color="#dddddd", linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)
    ax.legend(loc="upper left", bbox_to_anchor=(1.0, 1.0))
    fig.tight_layout()
    fig.savefig(save_path, dpi=150)
    print(f"Saved disturbance-comparison bar chart to {save_path}")
    return groups


def plot_mpc_solve_time(save_path="experiment_g_mpc_solve_time.png"):
    """
    Per-step IPOPT solve time along the nominal trajectory - the
    real-time-feasibility discussion (rozdzial_09_10_11_dodatki_szkielet.md
    9.4) has only ever cited aggregate numbers; this is its first figure.
    """
    params = VehicleParams()
    weights = MpcWeights()
    state0 = nominal_scenario()
    times, states, summary = run_mpc(state0, params, weights, **_MPC_KWARGS)
    solve_times = summary["step_solve_times_s"]
    step_times = times[:len(solve_times)]

    dt = _MPC_KWARGS["dt"]
    fig, ax = plt.subplots(figsize=(8, 5), facecolor="#fcfcfb")
    ax.plot(step_times, solve_times, color=COLORS["MPC"], linewidth=1.5)
    ax.axhline(dt, color="#888888", linestyle="--", linewidth=1.2,
               label=f"budzet czasu rzeczywistego, dt={dt:.2f} s")
    ax.set_xlabel("czas misji [s]")
    ax.set_ylabel("czas rozwiazania NLP na krok [s]")
    ax.set_title("Czas rozwiazania MPC na krok, scenariusz nominalny")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(True, color="#dddddd", linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(save_path, dpi=150)
    print(f"Saved MPC solve-time plot to {save_path}")
    return solve_times


if __name__ == "__main__":
    # Computed once, shared between plot_success_rate_bars() and
    # plot_fuel_vs_robustness() - both need the same Monte Carlo sweep,
    # and re-running the 16-point grid / 20-trial Monte Carlo a second
    # time would cost another ~2.5 hours for no new information.
    grid_results = run_initial_condition_grid(_GRID_R0, _GRID_VZ0)
    mc_trials = run_monte_carlo_trials()

    p1 = plot_success_rate_bars(grid_results, mc_trials)
    p2 = plot_fuel_vs_robustness(mc_trials)
    p3 = plot_disturbance_comparison()
    p4 = plot_mpc_solve_time()

    print("\nAll 4 summary figures saved:")
    print(" - experiment_g_success_rate.png")
    print(" - experiment_g_fuel_vs_robustness.png")
    print(" - experiment_g_disturbance_comparison.png")
    print(" - experiment_g_mpc_solve_time.png")
