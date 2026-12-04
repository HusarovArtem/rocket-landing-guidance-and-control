<div align="center">

# 🚀 rocket-landing-guidance-and-control

### Autonomous Rocket Landing: PID, MPC and Analytic Guidance

*A 3D returning-first-stage simulator and three controllers — classic PID, a closed-form analytic guidance law, and MPC — compared statistically (grid + Monte Carlo), built from scratch, one tested step at a time.*

![status](https://img.shields.io/badge/status-in%20progress-yellow)
![phase](https://img.shields.io/badge/phase-F%20%7C%20thesis%20writing-blue)
![progress](https://img.shields.io/badge/progress-55%2F58%20steps-orange)
![python](https://img.shields.io/badge/python-3.14-3776AB)
![solver](https://img.shields.io/badge/NLP-CasADi%20%2B%20IPOPT-informational)

</div>

---

## 📖 Overview

This is an engineering thesis (*praca dyplomowa*) project: land a simulated rocket's returning first stage, autonomously, in 3D — with **three** controllers of increasing sophistication: a classic **PID** controller, a closed-form **analytic guidance law** (ZEM/ZEV + "suicide burn" feedback, same family as Apollo/SpaceX powered-descent guidance), and a **Model Predictive Control (MPC)** controller built on **CasADi + IPOPT** — and compare all three not just on one scenario, but statistically, across a start-condition grid and Monte Carlo trials with randomized initial conditions and vehicle parameters.

> **Research question:** To what extent do analytic guidance and MPC improve the accuracy, quality, and — above all — **robustness** (statistically measured success rate across a scenario grid and Monte Carlo trials) of a returning rocket's autonomous landing compared to a baseline PID controller, under limited thrust, model uncertainty, and disturbances?

> **Key finding so far:** evaluating a controller on a single nominal scenario is misleading — the classic flat-gain PID baseline looks fine on one scenario but scores **0/16** on the grid and **0/20** in Monte Carlo trials. The new analytic guidance controller, evaluated the same way, scores **16/16** and **20/20**. See [`rozdzial_05_pid.md`](thesis/docx/rozdzial_05_pid.md) §5.6 and [`rozdzial_06_naprowadzanie.md`](thesis/docx/rozdzial_06_naprowadzanie.md) §6.3.

It's deliberately **not** a 6-DoF, aerodynamically exact rocket simulator — see [Scope & Simplifications](#-scope--simplifications) below. The goal is a physically credible, fully-tested, reproducible GNC (Guidance, Navigation & Control) pipeline, not a maximally realistic one.

## 🧭 Table of contents

- [Overview](#-overview)
- [Progress](#-progress)
- [Architecture](#-architecture)
- [Tech stack](#-tech-stack)
- [Scope & simplifications](#-scope--simplifications)
- [Running it](#-running-it)
- [Where to read more](#-where-to-read-more)

## 📊 Progress

**55 / 58 steps done — Phases A-E fully complete (including both Phase E stretch goals), Phase F (thesis writing) underway.**

```
Phase A  Setup & housekeeping        ████████████████████ 8/8   ✅
Phase B  Physics & simulator         ████████████████████ 14/14 ✅
Phase C  Baseline PID controller     ████████████████████ 7/7   ✅
Phase D  Transition to MPC (CasADi)  ████████████████████ 10/10 ✅
Phase E  Experiments & robustness    ████████████████████ 11/11 ✅
Phase F  Thesis writing & finish     ████████████░░░░░░░░ 5/8   🔧 current
```

> Checkboxes below are the live source of truth for *what's actually been verified*, not just written — every item was manually run and checked before being ticked. Full step-by-step log with verification details: [`PROGRESS.md`](PROGRESS.md) (Polish, canonical) / [`PROGRESS.en.md`](PROGRESS.en.md) (English snapshot).

<details open>
<summary><b>✅ Phase A — Setup and housekeeping</b> (8/8)</summary>

- [x] Repo cleanup, old PyCharm boilerplate removed
- [x] Original thesis description preserved for reference
- [x] `pyproject.toml` with numpy / scipy / matplotlib / casadi / pytest
- [x] Installation smoke test (numpy, matplotlib, pytest)
- [x] CasADi + IPOPT installed and sanity-checked on a toy NLP
- [x] Package skeleton (`src/rocket_landing/`)
- [x] Cross-session progress tracking set up
- [x] Physical model assumptions documented

</details>

<details open>
<summary><b>✅ Phase B — Physics and simulator</b> (14/14, no controller yet)</summary>

- [x] Vehicle parameters (mass, thrust limits, Isp, max tilt angle)
- [x] Free-fall gravity dynamics
- [x] Thrust-direction unit vector `d(alpha, beta)`
- [x] Full dynamics: gravity + thrust + mass consumption
- [x] Euler integrator
- [x] Manual free-fall verification vs. hand calculation
- [x] Manual constant-thrust verification vs. hand calculation
- [x] First pytest suite (`test_dynamics.py`)
- [x] RK4 integrator
- [x] RK4 vs Euler accuracy test (RK4 ~1000x more accurate)
- [x] Ground-contact detection (stop simulation at `z <= 0`)
- [x] Thrust & tilt-angle clamping (`actuators.py`)
- [x] Height/velocity/mass time-series plots
- [x] First 3D trajectory plot with lateral drift

</details>

<details>
<summary><b>✅ Phase C — Baseline PID controller</b> (7/7)</summary>

- [x] Landing target definition (`reference.py`): pad at origin, zero velocity
- [x] Simple PID on vertical velocity (`controllers/pid.py`)
- [x] Closed-loop PID test (vertical motion only): stable touchdown at -8.06 m/s, not yet soft but no divergence
- [x] Extend PID to horizontal position (x, y): `pid_x`/`pid_y` on position error, steering thrust tilt angles
- [x] Closed-loop simulation (`simulate_pid` in `simulation.py`): state → 3 PIDs → physics; stable on both axes (x/y overshoot, vz=-9.59 m/s at touchdown, not yet soft)
- [x] First landing metrics (`metrics.py`): position error ≈30.6 m, touchdown speed ≈10.8 m/s, fuel used ≈1772 kg
- [x] First full PID landing, plotted and evaluated (`plot_full_pid_landing()`): 3D path visibly overshoots the pad, time series confirm metrics

</details>

<details>
<summary><b>✅ Phase D — Transition to MPC (CasADi)</b> (10/10)</summary>

- [x] Symbolic dynamics in CasADi (`casadi_dynamics()` in `controllers/mpc.py`): independent rewrite, numerically matches `dynamics.py` exactly on hover + tilted test cases
- [x] CasADi RK4 discretization (`casadi_rk4_step()`, independent of the simulator's integrator): matches `rk4_step()` exactly on hover + tilted test cases, different `dt` values
- [x] Cost function as CasADi expressions (`stage_cost()`, `terminal_cost()` in `controllers/mpc.py`): manually verified against hand-worked values, `stage_cost` ≈ 50230.25, `terminal_cost` = 61.8
- [x] NLP construction: decision variables + dynamics constraints (`build_mpc_nlp()` in `controllers/mpc.py`, CasADi `Opti`): fully-pinned test case solved by IPOPT matches a manual `casadi_rk4_step` chain exactly (max diff 0.0)
- [x] State & actuator constraints (`add_state_and_actuator_constraints()` in `controllers/mpc.py`): thrust/tilt bounds correctly pin to their limits under a maximizing objective; forced through-the-ground and over-burn scenarios correctly reported INFEASIBLE by IPOPT
- [x] Single open-loop NLP solve / trajectory preview (`solve_open_loop_trajectory()` in `controllers/mpc.py`): wires cost + constraints + initial condition together, IPOPT finds an optimal, fully constraint-respecting solution; revealed that today's placeholder weights don't yet produce braking behavior (expected — see [`rozdzial_07_mpc.md`](thesis/docx/rozdzial_07_mpc.md) §7.4; turned out NOT to be a weight-tuning problem at all — see §7.11 / step 47)
- [x] Receding-horizon MPC loop (`simulate_mpc()` in `controllers/mpc.py`): re-solves the NLP from the real current state every step, applies only `U_opt[:, 0]` via the simulator's own `rk4_step()`/`clamp_control()` (independent of the controller's internal CasADi model); verified over 5 real steps that the applied control genuinely changes step to step (plan is recomputed, not cached)
- [x] Warm-start from the previous solution (`simulate_mpc()` feeds its own shifted solution forward as the next solve's initial guess): verified over 8 real steps — identical iteration count on step 0 (no prior solution either way), drastically fewer IPOPT iterations from step 1 onward (92 vs 349 total), nearly identical final states
- [x] Solver-failure handling (`simulate_mpc()` catches IPOPT `RuntimeError`, logs a warning, falls back to the last applied control or a hover default): verified on a normal scenario (0 failures) and a deliberately infeasible-from-the-start one (failure logged, exact hover-thrust fallback applied, simulation did not crash)
- [x] First full nominal MPC landing + plots (`plot_full_mpc_landing()` in `scripts/plot_profile.py`): full closed loop runs start-to-finish without crashing, but with today's un-tuned weights the landing is **not soft** — touchdown at ≈49.39 m/s (worse than the PID baseline's 10.8 m/s), 30/83 real steps needed the step-38 fallback near the ground, ~10.2 avg IPOPT iterations/step thanks to warm-starting. `vz` accelerates downward at first (position-error term dominates), then starts braking too late once position error shrinks near the pad — confirming, over a full flight, the step 35/36 finding. **Resolved in step 47** (§7.11): not a weight-tuning issue — the soft terminal cost let the controller defer landing indefinitely; a hard terminal constraint + shrinking horizon fixes it (0.95 m/s touchdown, 0.77m position error, 0 solver failures), prototype-verified, integration pending

</details>

<details open>
<summary><b>✅ Phase E — Experiments and robustness</b> (11/11, both stretch goals complete)</summary>

- [x] Standardized scenarios & metrics for PID and MPC (`experiments/runners.py`: `nominal_scenario()`, `run_pid()`/`run_mpc()` returning the same `landing_summary` format for both): verified to exactly reproduce the already-confirmed PID (steps 27-29) and MPC (step 39) results
- [x] Migrate parameters to `configs/*.yaml` (`VehicleParams`/`MpcWeights` gained an optional `config_path` arg + `_load_from_yaml()`, defaulting to unchanged behavior): verified 14/14 fields identical between hardcoded defaults and `configs/vehicle_nominal.yaml`/`configs/mpc_weights_default.yaml`
- [x] Experiment A — nominal PID vs MPC comparison (`experiments/experiment_a.py`): side-by-side table confirms PID currently wins on every metric except fuel (position error 30.58 vs 57.39 m, touchdown speed 10.83 vs **49.39 m/s**, fuel 1772 vs 724 kg) — an honest baseline *before* the step 47 fix, not a final verdict (post-fix MPC touchdown speed is 0.95 m/s, well under PID's 10.83 m/s — see step 47 below)
- [x] Add wind (`environment.py`: `Wind` class, constant disturbance acceleration — wired into the REAL simulator only, never the MPC's internal model): verified against analytic kinematics in isolation, then via `experiment_a_wind()` — PID position error 30.58→16.32 m (wind coincidentally cancels PID's existing overshoot bias, not a general improvement), MPC 57.39→66.74 m, fuel essentially unchanged for both (purely lateral disturbance)
- [x] Initial velocity/mass error variants — Experiment C (`experiments/experiment_c.py`: `scenario_with_initial_error()`, `experiment_c_initial_error()`): rocket actually starts falling 10 m/s faster (vz=-60) and 500 kg lighter (24500 kg) than the nominal scenario assumed, controller sees the real starting state correctly — PID position error 30.58→11.08 m but touchdown speed 10.83→**25.01 m/s** (less time to brake), MPC 57.39→56.78 m / 49.39→54.29 m/s; a genuine speed/accuracy trade-off, not an inconsistency
- [x] MPC-vs-"real" model mismatch (`experiment_a_model_mismatch()`): real engine 10% weaker (360 vs 400 kN) and 10% less efficient (Isp 270 vs 300s) than the MPC's internal model assumes — PID barely changes (30.58→31.05 m, 10.83→10.54 m/s, since it has no engine model to be wrong about, just +200 kg fuel from worse Isp), MPC's touchdown speed gets **11.6% worse** (49.39→55.14 m/s) specifically because it plans braking assuming thrust it doesn't actually have — textbook plant-model mismatch
- [x] Experiment D — MPC parameter sweep + structural fix, **both parts verified in the real codebase** (`check_step47_part1.py`, `check_step47_part2.py`). Part 1 (`metrics.py`'s new `landed` flag + `experiments/experiment_d.py` — all 18 sweep rows reproduce the prototype exactly): swept the 5 parameters the thesis plan names (horizon, terminal weight, control-change penalty, control frequency, tilt limit) one at a time — **none** of them meaningfully improve real touchdown speed (stays in the 45-68 m/s "crash" band); the one parameter that does (`Qv`, velocity-error weight) hits a ceiling where pushing further just makes the sim run out of fuel hovering instead of landing (that's what the new `landed` flag catches). Part 2 — the actual fix: a **hard terminal constraint** + a **shrinking horizon** (instead of relying on cost weights alone, exactly what `plan_original.md` itself warned was needed) achieves a genuine soft landing with *unchanged* weights: **0.953 m/s touchdown, 0.772m position error, 0 solver failures** — the first config in the whole project to meet the §8.1 soft-landing bar. Caught two real transcription bugs along the way (`<=` misplaced inside `ca.sumsqr()`; a typo'd duplicate `shrink_horizon_to` parameter that silently disabled the horizon-shrinking entirely). Full derivation: [`rozdzial_07_mpc.md`](thesis/docx/rozdzial_07_mpc.md) §7.11
- [x] Experiment B — initial-condition success/failure map (`experiments/experiment_b.py`, `check_step46.py`), 4×4 grid (r0 ∈ {10,75,150,200}m × vz0 ∈ {-30,-45,-60,-80}m/s, 16 points × 2 controllers = 32 full closed-loop runs, ~123 min total): **PID meets the §8.1 soft-landing bar in 0/16 points (never)** — touchdown speed always far over 1 m/s regardless of starting condition. **MPC meets it in 7/16 (44%)**, but success is concentrated close to the pad — all 4 speeds succeed at r0=10m, only the slowest succeeds by r0=150m, and **none** succeed at r0=200m. Answers the open question from step 47: the fixed config (N=240, eps_v=0.15) tuned on one nominal scenario does **not** generalize uniformly — it degrades with lateral distance, especially combined with fall speed. Also corrected an earlier methodological error: a one-shot *open-loop* feasibility probe at the hardest corner (r0=200, vz0=-80) had suggested the config generalizes (feasible in 11.6s) — the real *closed-loop* run at that same point fails worst of all (71m error, 14.7 m/s touchdown), showing open-loop feasibility checks don't predict closed-loop performance. One genuine solver infeasibility occurred across the whole grid (r0=150, vz0=-80, step 40 — fallback applied, no crash). Full table: [`rozdzial_09_10_11_dodatki_szkielet.md`](thesis/docx/rozdzial_09_10_11_dodatki_szkielet.md) §9.2
- [x] Experiment E — Monte Carlo campaign (`experiments/experiment_e.py`, `check_step48.py`), 20 random trials (seed=48, random start point + direction + fall speed + ±10% random engine thrust/Isp error, ~6.2 hours total): **PID meets the §8.1 bar in 0/20 (0%), MPC in 3/20 (15%)**. The headline finding: of MPC's 17 failures, **45% (9/20) are not crashes at all — they're a "ran out of fuel just short of the ground" artifact** (near-zero touchdown speed but `landed=False`), and every single one of those 9 trials — and in fact all 12 trials with `isp_frac < 1.0` — has the engine *less fuel-efficient* than MPC's internal model assumes. Since Isp directly sets fuel burn rate, an overestimated Isp means the real rocket burns fuel faster than planned, so it runs dry right before satisfying the step-47 hard terminal constraint and falls back to hovering until fuel hits zero. Genuine crashes (4/20) need high fall speed *and* a weak engine; near-misses (4/20) are mostly far-from-pad cases, consistent with step 46. Conclusion: the step-47 structural fix is solid under a matched model (0 artifacts in step 46's 16 no-mismatch trials) but specifically fragile to Isp underestimation, not thrust error or distance. **Follow-up:** two independent fix attempts were tried and both left the same 9 trials unchanged — (1) a real transcription bug in the terminal-constraint slack relaxation was found and fixed, (2) all 20 trials were re-run fully process-isolated (`ProcessPoolExecutor`, ruling out solver-state degradation from many sequential IPOPT solves). Neither changed the outcome, confirming this is a genuine, repeatable robustness limitation of the step-47 fix, not a bug. Full breakdown: [`rozdzial_09_10_11_dodatki_szkielet.md`](thesis/docx/rozdzial_09_10_11_dodatki_szkielet.md) §9.5
- [x] *(stretch)* Aerodynamic drag (`experiments/experiment_f.py`, quadratic drag wired into the REAL simulator only, never MPC's internal model — same pattern as wind/model-mismatch): MPC still meets the §8.1 bar with drag on — position error ≈0.91m (vs 0.77m without, limit ≤2m), touchdown speed ≈0.82 m/s (vs 0.95 m/s without — *better*, limit ≤1 m/s). Drag always opposes velocity, so it gives the real rocket extra, unplanned vertical braking the MPC model doesn't expect — a mild net positive, unlike step 48's Isp-mismatch fragility.
- [x] *(stretch)* Orientation / body-tilt extension — rate-limited thrust-vector-control (TVC) actuator, **not** full 6-DoF (no quaternions/moment of inertia/torques, per `thesis/plan_original.md`'s explicit exclusion). Breaking change: state grows 7→9 (`alpha`/`beta` move into the state vector), control becomes `[thrust, alpha_rate, beta_rate]` (rates, not angles). **Part 1 (physics + PID)** (`check_step50.py`): new `max_tilt_rate` param, `clamp_control()`/new `clamp_state_angles()` split (rate vs. mechanical-angle limit), PID redesigned as a position→angle→rate cascade. Nominal landing with the new rate-limited actuator: 31.81m / 10.94 m/s (vs. 30.58m / 10.83 m/s baseline) — small, physically-sensible degradation from finite gimbal slew speed, not a bug. **Part 2 (MPC's CasADi model)** (`check_step50_part2.py`): `casadi_dynamics()` reads `alpha`/`beta` from state instead of control, `build_mpc_nlp()`'s state dimension grows to 9, `add_state_and_actuator_constraints()` gets both the updated rate bound on `U` and a brand-new hard bound on the state angles `X[7,:]`/`X[8,:]` (the NLP's own mechanical-stop constraint, since MPC's "state" is a decision variable, not something integrated step by step), and `simulate_mpc()`'s fallback control + real-state clamping updated to match. Verified: CasADi dynamics match the real simulator exactly (diff = 0.0), the rate and angle bounds both pin correctly (including a 50-step-horizon test proving the new angle constraint — not just the rate limit — is what's binding), and a full closed-loop run lands with the tilt angle moving and staying in bounds. Caught a third instance of the same `max_tilt_angle`↔`max_tilt_rate` transcription mix-up along the way.

**Extra, unnumbered iteration (2026-12-01)** — before starting Phase F, in response to a request for much stronger PID/MPC results for the defense: discovered that the classic flat-gain PID, which looks fine on `nominal_scenario()`, actually scores **0/16** on the Experiment B grid and **0/20** on the Experiment E Monte Carlo sweep (seed 48) — no amount of gain retuning fixes this, since a fixed-gain PID has no notion of remaining time-to-go. Added a **third controller**, a closed-form analytic guidance law (`simulate_guidance()`/`run_guidance()` — zero PID terms: a nonlinear "suicide burn" vertical feedback + a quadratic ZEM/ZEV-style horizontal terminal guidance law, same family as Apollo/SpaceX powered-descent guidance), which scores **16/16** and **20/20** on the same tests, under a raised `max_thrust=650000N`. The classic PID was kept byte-for-byte unchanged as a deliberate historical baseline — three controllers now live side by side for a genuine three-way thesis comparison. Also attempted the same kind of fix on the MPC side for its own step-50 regression (`Qv` 1.0→7.0 + the same thrust increase): fixes the nominal-scenario touchdown-speed miss, but — checked against the grid's worst corner — **does not generalize** (still fails badly there), the same overfitting trap demonstrated twice in one session. This prompted a thesis **title change** to foreground the three-controller, statistically-evaluated-robustness framing: *"Tworzenie oprogramowania w języku Python do symulacji, sterowania i statystycznej oceny odporności algorytmów lądowania rakiety (PID, naprowadzanie analityczne, MPC)"*. Full details: [`rozdzial_05_pid.md`](thesis/docx/rozdzial_05_pid.md) §5.6, [`rozdzial_06_naprowadzanie.md`](thesis/docx/rozdzial_06_naprowadzanie.md) §6.3, [`rozdzial_07_mpc.md`](thesis/docx/rozdzial_07_mpc.md) §7.12.

**Extra, unnumbered iteration (2026-12-02)** — a second follow-up, this time MPC-only: three robustness fixes tried directly in the real code, each validated against the *full* 16-point grid (now parallelized via `ProcessPoolExecutor`, was sequential before — hours → tens of minutes) and the full 20-trial Monte Carlo, not just the nominal scenario. **(1) `Qzem`** (an already-implemented but never-tuned horizontal ZEM/ZEV running-cost term) was tried at 0.05-5.0 and **reverted** — it's neutral at small values and actively worsens touchdown speed at larger ones, because the hard corners' real bottleneck is vertical braking, not lateral miss, and the extra cost term pulls thrust-allocation effort the wrong way. **(2) A pessimistic Isp margin for the NLP's own planning model** (`derated_planning_params()` in `controllers/mpc.py`, plans with Isp×0.85 while the real rocket flies on its true parameters) **was kept** — it directly fixes the step-48 fuel-exhaustion-hover mechanism: trials with `isp_frac<1.0` that previously ran the tank dry hovering now land cleanly, with no nominal-case regression. **(3) The solver-infeasibility fallback was replaced** with one step of the already-validated closed-form guidance law (suicide-burn + ZEM/ZEV) instead of the old ad-hoc "cancel vz and hold position" — a real landing attempt instead of a stall; it rescued one grid point (r0=10, vz0=-80) from a single transient solver failure, though it alone doesn't fix sustained fuel exhaustion. **Net result: Monte Carlo 3/20→7/20 (15%→35%), grid 5/16 (31%, the first full-grid number ever measured at the current Qv=7/max_thrust=650000 parameters)**. **A new, still-unfixed 4th failure mechanism was discovered along the way**: every grid point at the *slowest* fall speed (vz0=-30) fails via fuel exhaustion regardless of lateral distance or engine mismatch — isolated with a clean A/B test (same geometry, only vz0 changed) — a likely receding-horizon "hover trap" where a locally-reasonable near-hover glide burns more cumulative fuel over a long real mission than any single finite horizon window can see. Neither the Isp margin nor the new fallback fixes it; it's an open problem. The large-r0/high-|vz0| thrust-authority limitation from step 50 remains exactly as before (deliberately untouched — further derating planned thrust risked making it worse). Full breakdown: `project_mpc_robustness_investigation` memory note.

**Extra, unnumbered iteration (2026-12-03)** — a third follow-up, fixing the hover trap discovered the day before, without rolling back to the older (pre-this-iteration) 7/16 config. Diagnosed by elimination from a full step-46-to-HEAD parameter diff: `Qv` (velocity-tracking cost weight) 1.0→7.0 was the only changed, non-inert parameter that *tightens* rather than loosens the cost — the prime suspect. Confirmed via a dedicated isolation sweep (`experiments/experiment_qv_sweep.py`, new script) over `Qv ∈ {1,3,4,4.5,5,5.5,6,7}` on the 4 failing vz0=-30 points plus `nominal_scenario()` as a regression guard. Picked **`Qv=4.0`**: fixes 3 of the 4 vz0=-30 points with zero solver failures anywhere, while keeping nominal passing (0.994 m/s, just under the 1.0 m/s bar). Fully revalidated (not just the sweep subset): grid **5/16→7/16** (ties the historical step-46 best, while keeping every later improvement — gained 3 points, lost one new near-miss at r0=75/vz0=-60), Monte Carlo **7/20→8/20 (35%→40%)**, a *strict* improvement with zero trials lost. `r0=200,vz0=-30` remains unfixed at every Qv tested — the same category of inherently-hard far/slow corner as the already-known `r0=200,vz0=-80` limitation. PID was deliberately left untouched this round (its 0/16 score is an intentional baseline per the ch.5 narrative, not a bug to chase). Full breakdown: `project_mpc_robustness_investigation` memory note.

</details>

<details>
<summary><b>🔧 Phase F — Thesis writing and finish</b> (5/8)</summary>

- [x] Numerical verification & constraint-violation audit (`experiments/experiment_verification.py`, `check_step51.py`): an independent, post-hoc audit re-derives thrust and tilt-rate EXACTLY from the logged state trajectory alone (both are held constant across an RK4 step and the mass/angle ODEs don't depend on the state they drive, so RK4 integrates them with zero approximation error — confirmed by cross-checking against MPC's own real logged controls, reconstruction error ~1e-7, floating-point noise) — this means the same audit applies uniformly to PID/Guidance/MPC even though only MPC returns its raw control history. Ran across 3 scenarios (nominal, the just-fixed `r0=10,vz0=-30` hover-trap point, the known-hardest `r0=200,vz0=-80` corner) × all 3 controllers: **zero violations of thrust, tilt-rate, mass-floor, tilt-angle, or altitude bounds anywhere** — independent confirmation that `clamp_control()`/`clamp_state_angles()` are correctly enforced end-to-end. Timestep sensitivity (nominal scenario, 3 step sizes per controller): Guidance is essentially dt-invariant (touchdown speed 0.22-0.22 m/s across dt=0.025-0.1); PID drifts mildly (10.56-11.02 m/s); **MPC is genuinely dt-sensitive** — since `dt` also sets the NLP's own horizon discretization (not just real-trajectory integration), refining it from the production 0.1s to 0.05s (same ~24s horizon, held fixed by scaling N) shifts touchdown speed from 0.99 to **1.06 m/s — marginally failing the soft-landing bar on the nominal scenario**, while coarsening to 0.2s improves it to 0.92 m/s. Today's results are tied to the chosen dt=0.1 discretization, not a dt-converged solution — flagged as an open limitation for the thesis, not fixed here (that's a re-tuning question, outside step 51's verification-only scope).
- [x] Methodology & mathematical model chapter: content already existed (`thesis/docx/rozdzial_03_model.md` §3.1-3.5, `rozdzial_08_metodyka.md` §8.1-8.4, written during Phases C/E) — this step was a final consistency audit against the current code, not a from-scratch write. Found and fixed a real staleness bug: §3.3's numeric-values table still cited `dry_mass=22000`, `max_thrust=400000`, `max_tilt_rate=0.5` from before steps 46/48/50's parameter changes. Corrected to the current `params.py` values (`dry_mass=20000`, `max_thrust=650000`, `max_tilt_rate=1.0`) with the rationale for each change (step 48's fuel reserve, step 46's thrust bump for the worst Monte Carlo corner, step 50's NLP-stiffness fix). Chapter 8 (methodology) checked clean — no stale numbers, its §8.1 7/16 criterion is still accurate after the "hover trap" fix.
- [x] MPC formulation & implementation chapter: same "audit, not rewrite" pattern as step 52 — found and fixed 3 real drifts between `rozdzial_07_mpc.md` and the current `controllers/mpc.py`. (1) §7.5-7.6 described the pre-step-50, 7-element state with angles as direct controls (`7×(N+1)` state matrix) — correct history for Phase D, but superseded since step 50 (9-element state, `9×(N+1)`, angles as state driven by rate controls); added a chapter-status note flagging exactly which subsections describe the old shape, without rewriting the historical narrative itself. (2) The cost-function formula in §7.4 cited a nonexistent `Pf` weight (terminal velocity actually shares `Qf` with position) and omitted the `Qzem` term added in the 2026-12-02 session — fixed both. (3) **Biggest find:** §7.11 described the terminal soft-landing constraint as 100% hard (`opti.subject_to`, "not a cost term") — the actual code relaxes it with a non-negative slack variable (`<= eps² + slack`, heavily penalized via `slack_penalty=1e5`) specifically so the solver returns its best attempt instead of `INFEASIBLE` when a tight landing is genuinely impossible. This slack mechanism partly explains the "hard near-miss" failure pattern documented in §7.14 (touchdown speeds 1.01-1.46 m/s, just past the bar) — added a precise clarifying paragraph in §7.11.
- [x] Experiments & results chapter — same "audit, not rewrite" pattern as steps 52/53, refreshed under the current config (`max_thrust=650000`, `Qv=4.0`, Isp planning margin 0.85). Two real bugs found and fixed: (1) a panel-order inconsistency in `experiment_b.py::plot_success_failure_map()` and `experiment_e.py::plot_mc_scatter()` (was PID-Guidance-MPC, didn't match the "worst→best" PID→MPC→Guidance narrative used everywhere else) — fixed, and both figures (`expreriment_b_map.png`, `experiment_e_scatter.png`) regenerated from a full from-scratch rerun (grid: 3593s/16 points; Monte Carlo: 5720s/20 trials) with identical pass/fail numbers to the prior run (PID 0/16 & 0/20, Guidance 16/16 & 20/20, MPC 7/16 & 8/20) — only the panel order changed, confirming no regression; (2) the step-48 fuel-exhaustion-hover artifact (previously ~45% of MPC's Monte Carlo failures) is now fully gone (`fails=0/20` everywhere) following the Isp margin + `Qv=4.0` fixes from the 2026-12-02/03 iterations. Added three new "hero" 3D visualizations (`experiments/experiment_f_trajectories.py`): a 3-panel PID/MPC/Guidance 3D comparison, a height-vs-time overlay, and a 6-trajectory Guidance "fan" colored by initial lateral offset — fixed, non-cycled per-controller palette (PID `#257de0`, MPC `#f47230`, Guidance `#00b894`) used consistently with the grid/scatter plots. Headline finding highlighted in the refreshed chapter: **MPC passes the §8.1 bar on the nominal scenario by a hair** (0.994 m/s, 0.006 m/s margin) **but fails it under every single disturbance tested** (wind, initial-condition error, model mismatch — touchdown speed 0.99→1.22/1.34/1.01 m/s), while **Guidance stays robust in all of them** (≤0.27 m/s touchdown everywhere), at the cost of the highest fuel use (3093 kg vs. PID's 1772 kg / MPC's 1928 kg) — the central robustness argument for chapter 10. Full details: [`rozdzial_09_10_11_dodatki_szkielet.md`](thesis/docx/rozdzial_09_10_11_dodatki_szkielet.md) §9.1/§9.2/§9.3/§9.5.
- [x] Conclusions, limitations & final README — filled in the remaining chapter 10/11 subsections (`rozdzial_09_10_11_dodatki_szkielet.md`) as a synthesis of already-verified results, no new experiment runs needed: §10.1 (three-way nominal-scenario comparison), §10.2 (robustness synthesis across the grid/disturbances/Monte Carlo — the key sentence: MPC's nominal "pass" does not carry over to any of the three individually-tested disturbances in §9.3), §10.4 (six limitation points: physical model scope, MPC's non-converged dt, the solver's slack-relaxed terminal constraint, Monte Carlo sample size, MPC's compute cost — 2301s median per trial, and the vehicle's educational/example parameters), and the full chapter 11 (11.1 answers the research question from ch.1.2: Guidance > MPC > PID on robustness, each with a documented cost; 11.2 six-point contribution list; 11.3 six concrete extensions). Also rewrote README's "Running it" section from a single pytest line into a full reproduction table — one command per chapter-9 experiment (`python -c "from experiments.X import Y; Y()"`), with measured runtimes (grid ~60 min, Monte Carlo ~95 min, the rest seconds-to-minutes) and a note on `ProcessPoolExecutor`/`max_workers` for machines with fewer than ~10 cores.
- [ ] Thesis polish pass (session 2026-12-04) — **done:** fixed letter-spaced code blocks in the `.docx` build (OOXML `jc`/schema-order bug in `reference.docx`'s "Source Code" style), confirmed the title must be fully uppercase per the dean's procedure §1.1, fixed bibliography auto-renumbering ("1." on every entry) and citation compliance (removed 4 never-cited entries per §1.6), swept the thesis for unprofessional mid-sentence ALL-CAPS emphasis. The analytic Guidance controller now gets equal billing to PID/MPC: thesis chapter 5 ("PID + Guidance", with Guidance as a buried §5.7 subsection) is split into chapter 5 = PID and a standalone new chapter 6 = Naprowadzanie analityczne (`rozdzial_06_naprowadzanie.md`), cascading a full +1 renumbering through chapters 7-11 and every cross-reference across the whole thesis plus `README.md`/`docs/assumptions.md`; README's architecture section fixed too. Also rewrote the thesis's "iteration log" style passages (duplicate pre/post-calibration asides in the experiments chapter, the multi-session Monte-Carlo-fix history) into a final-result-focused narrative, keeping every number and finding. Final compiled thesis: 98,404 chars (required range for an engineering thesis, procedure p.15 §2.6: 80,000-110,000). **Queued for hand-transcription** (see `CODE_TO_BE_REWRITTEN.py`): unit tests for every currently-uncovered function, and 4 new summary plots (success-rate bars, fuel-vs-robustness scatter, disturbance comparison, MPC solve-time).
- [ ] Oral-exam prep for the thesis question — scope corrected 2026-12-03: per the actual dean's procedure (`procedura_dyplomowania_na_kierunkach_studiow_prowadzonych_na_wzmit.pdf`, part II §3), the defense is a **purely oral** 3-question exam (two random questions from the whole study program, one about the thesis) — no slides, demo, or presentation deck is required anywhere in the document. Slides/demo/English report are deliberately dropped from this step (optional portfolio material, not a thesis requirement); this step is now just rehearsing a confident, notes-free oral summary of the thesis grounded in the chapter 9-11 numbers.
- [ ] Defense rehearsal (anticipated thesis-specific questions: MPC's non-convergence w.r.t. timestep, insufficient thrust at far/fast grid corners, model verification, the accuracy/robustness/compute trade-off between the three controllers)

</details>

> **Maintenance note (for future-me / Claude):** this checklist is updated in lockstep with `PROGRESS.md` every time a step is checked off there — if you're reading this and it looks stale, re-sync it against `PROGRESS.md` first.

## 🏗️ Architecture

```
rocket-landing-mpc/
├── src/rocket_landing/
│   ├── params.py          # vehicle constants (mass, thrust, Isp, tilt limit)
│   ├── dynamics.py        # equations of motion + thrust-direction vector
│   ├── integrators.py     # Euler, RK4
│   ├── actuators.py       # thrust / tilt-angle clamping
│   ├── simulation.py      # fixed-control simulation loop + landing detection + analytic Guidance controller (simulate_guidance())
│   ├── reference.py       # landing target (position, velocity)
│   ├── controllers/       # pid.py (PID), mpc.py (MPC)
│   ├── environment.py     # wind etc. (Phase E)
│   └── metrics.py         # landing error, fuel use, violations (Phase C/E)
├── scripts/                # manual plotting scripts
├── tests/                  # pytest suite
├── experiments/             # PID vs MPC experiment runners (Phase E)
├── configs/                 # YAML configs (Phase E)
├── docs/assumptions.md      # physical model assumptions (+ .en.md)
└── thesis/plan_original.md  # full original thesis brief (+ .en.md)
```

Design principle (from the original brief): **dynamics never depends on the controller, and the controller never depends on visualization** — so any of the three controllers (PID, analytic guidance, MPC) can be swapped in without touching the simulator.

## 🛠️ Tech stack

| Tool | Role |
| --- | --- |
| **Python 3.14** | implementation language |
| **NumPy / SciPy** | numerics, integration |
| **CasADi + IPOPT** | symbolic modeling & nonlinear optimization for MPC |
| **Matplotlib** | time-series & 3D trajectory plots |
| **pytest** | automated physics/controller/metrics tests |

## 🎯 Scope & simplifications

**Included:** 3D translational dynamics, variable mass (fuel burn via Isp), bounded thrust, bounded thrust-tilt angle with a rate-limited TVC/gimbal actuator (step 50 — tilt angle is state, not an instantaneous control), gravity, aerodynamic drag (step 49 — constant/height-independent, see simplification below).

**Explicitly excluded (by design, not yet):**
- Drag is height-independent (no air-density falloff with altitude) — a deliberate simplification, not yet modeled
- No full 6-DoF body-orientation dynamics — the thrust-tilt angle has a bounded slew rate (step 50) but there's still no quaternions/moment of inertia/torques/attitude control of the body itself, just a unit-vector thrust direction with a realistic actuator lag
- No propellant slosh, body flexibility, or engine turbomachinery
- No real planet physics (no Earth rotation/Coriolis, no real atmosphere) — flat local frame, constant gravity
- Vehicle parameters are a plausible **educational "toy" rocket**, not a real one (e.g. not Falcon 9 data)

Full rationale: [`docs/assumptions.md`](docs/assumptions.md) ([English](docs/assumptions.en.md)).

## ▶️ Running it

### Setup

```bash
python -m venv .venv
source .venv/bin/activate
pip install -e .
```

### Unit tests (seconds)

```bash
pytest tests/ -v
```

### Reproducing the thesis results (chapter 9)

Experiment entry points are plain functions in `experiments/`, run via
`python -c "from experiments.<module> import <function>; <function>()"`
(not `python experiments/<module>.py` directly — that breaks the
`experiments`-package-relative imports with a `ModuleNotFoundError`).
Each one prints the exact numbers quoted in the corresponding chapter-9
subsection and, where noted, saves a PNG into the repo root (move it into
`scripts/steps/` to match the committed copies). All runs below use the
production MPC config (`N=240, dt=0.1, shrink_horizon_to=10, eps_r=2.0,
eps_v=0.15`, `Qv=4.0`, Isp planning margin 0.85) baked into each script.

| Command | Reproduces | Runtime |
| --- | --- | --- |
| `python -c "from experiments.experiment_a import experiment_a; experiment_a()"` | §9.1 nominal scenario, PID/Guidance/MPC table | seconds |
| `python -c "from experiments.experiment_a import experiment_a_wind; experiment_a_wind()"` | §9.3 constant-crosswind disturbance | seconds |
| `python -c "from experiments.experiment_c import experiment_c_initial_error; experiment_c_initial_error()"` | §9.3 initial-condition error | seconds |
| `python -c "from experiments.experiment_c import experiment_c_model_mismatch; experiment_c_model_mismatch()"` | §9.3 engine model mismatch (thrust/Isp ×0.9) | seconds |
| `python -c "from experiments.experiment_f import experiment_f_drag; experiment_f_drag()"` | §9.6 aerodynamic drag (stretch goal) | seconds |
| `python -m experiments.experiment_f_trajectories` | §9.1 figures — 3-way 3D comparison, height-vs-time overlay, Guidance trajectory fan (`experiment_f_three_way_3d.png`, `experiment_f_three_way_height.png`, `experiment_f_guidance_fan.png`) | ~1 min |
| `python -c "from experiments.experiment_b import experiment_b_grid_map; experiment_b_grid_map()"` | §9.2 4×4 initial-condition grid + `expreriment_b_map.png` (parallelized, one process per grid point) | ~60 min |
| `python -c "from experiments.experiment_e import experiment_e_monte_carlo; experiment_e_monte_carlo()"` | §9.5 20-trial Monte Carlo (seed=48) + `experiment_e_scatter.png` (parallelized, one process per trial) | ~95 min |
| `python -m experiments.experiment_verification` | §10.3 exact constraint-violation audit + timestep-sensitivity sweep | a few minutes |

The grid and Monte Carlo runs default to `os.cpu_count()` worker processes
(`ProcessPoolExecutor`) — on a machine with fewer than ~10 cores, pass
`max_workers=` explicitly or expect a longer wall time than the figures
above (measured on a 10-core machine).

(Plotting scripts under `scripts/` are run individually, e.g. `python scripts/plot_profile.py`, and open a Matplotlib window.)

## 📚 Where to read more

| File | Contents |
| --- | --- |
| [`PROGRESS.md`](PROGRESS.md) | Canonical, live step-by-step log (Polish) |
| [`PROGRESS.en.md`](PROGRESS.en.md) | English snapshot of the above |
| [`thesis/plan_original.md`](thesis/plan_original.md) | Full original thesis brief: math, architecture, experiment plan, literature (Polish) |
| [`thesis/plan_original.en.md`](thesis/plan_original.en.md) | English translation of the above |
| [`docs/assumptions.md`](docs/assumptions.md) | Physical model assumptions (Polish) |
| [`docs/assumptions.en.md`](docs/assumptions.en.md) | English translation of the above |

---

<div align="center">

*A thesis project in Guidance, Navigation & Control — built and verified one step at a time.*

</div>
