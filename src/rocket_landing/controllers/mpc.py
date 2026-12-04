import copy
import time

import casadi as ca
import numpy as np
import logging
import yaml

from rocket_landing.actuators import clamp_control, clamp_state_angles
from rocket_landing.integrators import rk4_step

logger = logging.getLogger(__name__)

def casadi_dynamics(state, control, params):
    """
    Symbolic (CasADi) version of dynamics.py's dynamics(): same model
    (gravity + thrust + fuel burn, no air resistance), written with
    ca.sin/ca.cos instead of np.sin/np.cos so it can be used inside a
    symbolic NLP. state is 9 elements, control is 3 - same layout as
    dynamics().
    """
    vx = state[3]
    vy = state[4]
    vz = state[5]
    mass = state[6]
    alpha = state[7]
    beta = state[8]

    thrust = control[0]
    alpha_rate = control[1]
    beta_rate = control[2]

    az_gravity = 0.0 - params.g

    dir_x = ca.sin(alpha) * ca.cos(beta)
    dir_y = ca.sin(beta)
    dir_z = ca.cos(alpha) * ca.cos(beta)

    ax = thrust * dir_x / mass
    ay = thrust * dir_y / mass
    az = az_gravity + thrust * dir_z / mass

    mass_rate = -thrust / (params.isp * params.g0)

    return ca.vertcat(vx, vy, vz, ax, ay, az, mass_rate, alpha_rate, beta_rate)

def casadi_rk4_step(state, control, params, dt):
    """Symbolic version of integrators.py's rk4_step(), using casadi_dynamics."""
    k1 = casadi_dynamics(state, control, params)
    k2 = casadi_dynamics(state + dt / 2 * k1, control, params)
    k3 = casadi_dynamics(state + dt / 2 * k2, control, params)
    k4 = casadi_dynamics(state + dt * k3, control, params)
    return state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

class MpcWeights:
    """
    Tuning knobs for the MPC cost function - one scalar weight per cost
    term, applied equally across all 3 axes. See stage_cost()/
    terminal_cost() for how each weight is actually used.
    """

    def __init__(self, config_path=None):
        self.Qr = 1.0    # running cost: position error
        self.Qv = 4.0    # running cost: velocity error (was 1.0 - the hard
                         # terminal constraint alone only pins down the
                         # FINAL state, saying nothing about how velocity
                         # should decay on the way there; this shapes the
                         # whole approach, which fixed the step-50
                         # touchdown-speed miss on the guided-descent
                         # config (1.163->0.994 m/s at Qv=4.0) - not the 50
                         # that caused a fuel-burning hover artifact in the
                         # step-47 sweep, well below that cliff edge.
                         # Lowered from 7.0 on 2026-12-02: 7.0 fixed the
                         # above but broke all 4 vz0=-30 grid points (the
                         # "hover trap", new solver instability at slow
                         # fall speed - see project_mpc_robustness_
                         # investigation memory). A Qv sweep over
                         # {1,3,4,4.5,5,5.5,6,7} on those 4 points plus the
                         # nominal scenario found Qv=4.0 as the best
                         # tradeoff: fixes 3 of 4 vz0=-30 points with ZERO
                         # solver failures anywhere, while still keeping
                         # nominal passing (touchdown 0.994 m/s, tight but
                         # under the 1.0 m/s bar). r0=200,vz0=-30 stays
                         # unfixed at every Qv tried (1 through 7) - an
                         # inherently hard far/slow corner, same category
                         # as the already-known r0=200,vz0=-80 limitation,
                         # not something Qv tuning alone resolves.
        self.R = 1e-6    # running cost: control effort (thrust is in
                         # Newtons, so this must stay tiny or it dominates)
        self.S = 1e-6    # running cost: control change between steps (jerk)
        self.Qf = 10.0   # terminal cost: final position/velocity error
        self.w_m = 0.001 # terminal cost: fuel used (small - matters less
                         # than actually landing well)

        # Cost of using the eps_r/eps_v terminal "slack" - large on
        # purpose, so the solver only uses it when truly infeasible
        # otherwise (see solve_open_loop_trajectory()).
        self.slack_penalty = 1e5

        # Horizontal ZEM (Zero-Effort-Miss) running cost weight: penalizes
        # (pos_xy + vel_xy*t_go)^2 / t_go^2 at each horizon step, where
        # t_go is the known remaining horizon time (N-k)*dt - the same
        # time-to-go-normalized quantity the working closed-form Guidance
        # controller already uses (simulate_guidance()), instead of a flat
        # Qr*pos_err^2 that can't tell how much time is actually left to
        # correct a lateral offset. See stage_cost(). 0.0 = off (default,
        # no behavior change) until tuned.
        self.Qzem = 0.0

        if config_path is not None:
            self._load_from_yaml(config_path)

    def _load_from_yaml(self, config_path):
        with open(config_path) as f:
            data = yaml.safe_load(f)

        for field in ("Qr", "Qv", "R", "S", "Qf", "w_m", "slack_penalty", "Qzem"):
            if field in data:
                setattr(self, field, data[field])

def stage_cost(state, control, control_prev, target, weights, t_go):
    """
    Cost added at one horizon step k:
        Qr*||pos_error||^2 + Qv*||vel_error||^2 + R*||control||^2
        + S*||control - control_prev||^2 + Qzem*||zem_xy||^2 / t_go^2

    t_go: known remaining horizon time at this step, (N-k)*dt, floored at
    dt - a plain float (not symbolic), since N/k/dt are all known when
    the NLP is built. Used only by the Qzem term below.

    The Qzem term adds a horizontal (x,y) Zero-Effort-Miss cost:
    zem_xy = pos_xy + vel_xy*t_go is where the vehicle would end up
    laterally if no further lateral correction were applied for the
    remaining time t_go - the same quantity simulate_guidance()'s ZEM/ZEV
    law drives to zero. Dividing by t_go^2 makes the same lateral miss
    matter more as less time remains, instead of a flat Qr*pos_err^2
    that can't distinguish "100m off with 20s left" from "100m off with
    2s left". 0 by default (weights.Qzem == 0) - no behavior change
    unless explicitly enabled.
    """
    position = state[0:3]
    velocity = state[3:6]

    position_error = position - target.position
    velocity_error = velocity - target.velocity

    position_cost = weights.Qr * ca.sumsqr(position_error)
    velocity_cost = weights.Qv * ca.sumsqr(velocity_error)
    control_cost = weights.R * ca.sumsqr(control)

    delta_u = control - control_prev
    delta_control_cost = weights.S * ca.sumsqr(delta_u)

    pos_xy_error = position_error[0:2]
    vel_xy_error = velocity_error[0:2]
    zem_xy = pos_xy_error + vel_xy_error * t_go
    zem_cost = weights.Qzem * ca.sumsqr(zem_xy) / t_go**2

    return position_cost + velocity_cost + control_cost + delta_control_cost + zem_cost


def terminal_cost(state, initial_mass, target, weights):
    """
    Cost added once, at the end of the horizon (step N) - rewards
    actually reaching the landing target, not just passing near it:
        Qf*||pos_error_N||^2 + Qf*||vel_N||^2 + w_m*(initial_mass - mass_N)
    No control term - there's no control decision after the last state.
    """
    position = state[0:3]
    velocity = state[3:6]
    mass = state[6]

    position_error = position - target.position

    position_cost = weights.Qf * ca.sumsqr(position_error)
    velocity_cost = weights.Qf * ca.sumsqr(velocity)
    fuel_cost = weights.w_m * (initial_mass - mass)

    return position_cost + velocity_cost + fuel_cost

def build_mpc_nlp(params, N, dt):
    """
    Builds the decision variables and dynamics constraints of the MPC
    NLP: state trajectory X (9 x N+1) and control trajectory U (3 x N),
    tied together by casadi_rk4_step at every consecutive pair of
    steps. No cost function or bounds yet - those are added by
    add_state_and_actuator_constraints()/solve_open_loop_trajectory().

    Returns (opti, X, U) so the caller can keep adding to the same
    problem.
    """
    opti = ca.Opti()

    X = opti.variable(9, N + 1)
    U = opti.variable(3, N)

    for k in range(N):
        x_next_predicted = casadi_rk4_step(X[:, k], U[:, k], params, dt)
        opti.subject_to(X[:, k+1] == x_next_predicted)

    return opti, X, U


def add_state_and_actuator_constraints(opti, X, U, params):
    """
    Hard bounds on the actuator (thrust, tilt rate) and the predicted
    state (height >= 0, mass >= dry_mass, tilt angle within limits) -
    the same physical limits clamp_control()/clamp_state_angles()
    enforce on the real rocket, but given to the optimizer as
    constraints it must respect while searching, not applied after the
    fact.
    """
    thrust = U[0, :]
    alpha_rate = U[1, :]
    beta_rate = U[2, :]

    opti.subject_to(opti.bounded(params.min_thrust, thrust, params.max_thrust))
    opti.subject_to(opti.bounded(-params.max_tilt_rate, alpha_rate, params.max_tilt_rate))
    opti.subject_to(opti.bounded(-params.max_tilt_rate, beta_rate, params.max_tilt_rate))

    height = X[2, :]
    mass = X[6, :]
    alpha = X[7, :]
    beta = X[8, :]

    opti.subject_to(height >= 0)
    opti.subject_to(mass >= params.dry_mass)
    opti.subject_to(opti.bounded(-params.max_tilt_angle, alpha, params.max_tilt_angle))
    opti.subject_to(opti.bounded(-params.max_tilt_angle, beta, params.max_tilt_angle))


def derated_planning_params(params, isp_margin=1.0, thrust_margin=1.0):
    """
    Returns a shallow copy of params with isp and max_thrust scaled
    down by the given fractions (<=1.0) - a deliberately pessimistic
    engine model handed to the NLP's own planning dynamics
    (casadi_dynamics()/add_state_and_actuator_constraints()), so the
    plan it builds always assumes a WORSE engine than reality. Only
    the symbolic planning model sees this; the real rocket (rk4_step,
    called from simulate_mpc() with the true params/real_params) is
    never touched. 1.0 for either margin = no change.

    This targets the Monte Carlo fuel-exhaustion failure mode: when
    the real engine's Isp is below what the planner assumes
    (isp_frac<1.0 in experiment_e.py), the planner's own hard
    terminal/mass constraints become infeasible near the ground and
    simulate_mpc() falls back to a safety controller. Planning against
    a pessimistic isp/thrust from the start means the planned fuel/
    thrust budget already has the same margin baked in, so a real
    engine at or above that margin stays within what was planned for.
    """
    planning_params = copy.copy(params)
    planning_params.isp = params.isp * isp_margin
    planning_params.max_thrust = params.max_thrust * thrust_margin
    return planning_params


def solve_open_loop_trajectory(params, weights, target, x0, N, dt,
                               u_prev=None, X_guess=None, U_guess=None, eps_r=None, eps_v=None):
    """
    Builds and solves one full MPC NLP from a single starting state x0
    over a fixed horizon of N steps (not the closed loop - see
    simulate_mpc() for that). Wires together build_mpc_nlp(),
    add_state_and_actuator_constraints(), stage_cost()/terminal_cost(),
    plus the initial-state constraint pinning X[:, 0] == x0.

    u_prev: the control actually applied just before this solve, so the
    delta_u penalty at k=0 compares against something real once this is
    called repeatedly inside simulate_mpc(). None (a one-off solve)
    falls back to comparing U[:, 0] against itself.

    X_guess/U_guess: warm-start - a previous solve's own solution can be
    handed in as the starting guess for the next one, since consecutive
    closed-loop solves are very similar to each other.

    eps_r/eps_v: soft terminal constraints. Instead of a hard box the
    final predicted position/velocity error must satisfy exactly (which
    can make the whole NLP infeasible), a small non-negative slack
    variable is allowed through, but made expensive via
    weights.slack_penalty - the solver only uses it when a tight landing
    is genuinely impossible (e.g. model/engine mismatch), instead of
    raising with no answer at all.

    Returns (X_opt, U_opt, iter_count) as plain numpy arrays (9 x (N+1)
    and 3 x N).
    """

    opti, X, U = build_mpc_nlp(params, N, dt)
    add_state_and_actuator_constraints(opti, X, U, params)

    opti.subject_to(X[:, 0] == x0)

    slack_r = None
    slack_v = None
    if eps_r is not None:
        pos_err_N = X[0:3, N] - target.position
        slack_r = opti.variable()
        opti.subject_to(slack_r >= 0)
        opti.subject_to(ca.sumsqr(pos_err_N) <= eps_r**2 + slack_r)  # true 3D distance
    if eps_v is not None:
        slack_v = opti.variable()
        opti.subject_to(slack_v >= 0)
        opti.subject_to(ca.sumsqr(X[3:6, N]) <= eps_v**2 + slack_v)

    initial_mass = x0[6]

    cost = 0
    for k in range(N):
        if k > 0:
            control_prev = U[:, k-1]
        elif u_prev is not None:
            control_prev = u_prev
        else:
            control_prev = U[:, 0]
        t_go = max((N - k) * dt, dt)
        cost = cost + stage_cost(X[:, k], U[:, k], control_prev, target, weights, t_go)
    cost = cost + terminal_cost(X[:, N], initial_mass, target, weights)

    if slack_r is not None:
        cost = cost + weights.slack_penalty * slack_r
    if slack_v is not None:
        cost = cost + weights.slack_penalty * slack_v

    opti.minimize(cost)

    if X_guess is None:
        X_guess = np.tile(np.array(x0).reshape(-1, 1), (1, N+1))
    if U_guess is None:
        hover_u = np.array([params.initial_mass * params.g, 0.0, 0.0])
        U_guess = np.tile(hover_u.reshape(-1, 1), (1, N))

    opti.set_initial(X, X_guess)
    opti.set_initial(U, U_guess)

    opti.solver("ipopt", {"print_time": False}, {"print_level": 0})
    sol = opti.solve()

    return sol.value(X), sol.value(U), sol.stats()["iter_count"]


def simulate_mpc(state0, params, weights, target, N, dt,
                 max_steps=1000, warm_start=True, wind=None, real_params=None, shrink_horizon_to=None, eps_r=None, eps_v=None, drag=False,
                 planning_isp_margin=1.0, planning_thrust_margin=1.0):
    """
    The receding-horizon MPC loop: at every real step, solve a fresh
    NLP from the rocket's current REAL state, apply only the first
    control U[:, 0] to the real rocket, advance one real step, then
    discard the rest of the plan and repeat from the new state.

    The real rocket is advanced with rk4_step()/clamp_control() -
    deliberately NOT casadi_rk4_step() - so "what the MPC predicts" and
    "what actually happens" stay separate implementations (needed for
    model-mismatch experiments, where real_params differs from params).
    clamp_control() here is just a safety net against solver tolerance
    slack; the NLP's own bounds should already respect the limits.

    shrink_horizon_to: if given, the horizon length shrinks by one each
    real step (down to this floor) instead of staying fixed at N - lets
    a long horizon apply its hard terminal constraint at a real, fixed
    moment in time rather than deferring it forever.

    warm_start: hands each solve's own solution (shifted by one step)
    forward as the next real step's starting guess.

    planning_isp_margin/planning_thrust_margin: see
    derated_planning_params() - fractions (<=1.0, default 1.0 = no
    change) applied to the engine model the NLP itself plans against,
    so the plan always assumes a worse engine than the real one.

    On solver failure: falls back to one step of the same validated
    closed-form guidance law as simulate_guidance() (suicide-burn
    vertical braking + ZEM/ZEV horizontal correction), computed fresh
    from the current real state, rather than repeating a stale control
    - this is only a safety net for rare infeasible solves, not the
    main controller, but it is a real landing attempt (not just
    "cancel vz and hold position") since the NLP can go infeasible
    repeatedly in a row under a bad model mismatch.

    Returns:
        times, states   - one entry per REAL step (like simulate_pid)
        controls        - the control actually applied each step (only
                           ever U[:, 0] of whichever solve ran that step)
        iter_counts      - IPOPT iteration count per step (0 on failure)
        solve_failed     - bool per step, whether that solve failed
        solve_times      - wall-clock seconds spent in
                           solve_open_loop_trajectory() per step
                           (recorded on both success and failure, since
                           IPOPT still runs before raising)
    """
    times = [0.0]
    states = [np.array(state0, dtype=float)]
    controls = []
    iter_counts = []
    solve_failed = []
    solve_times = []

    u_prev = None
    X_guess = None
    U_guess = None

    if real_params is None:
        real_params = params

    planning_params = params
    if planning_isp_margin != 1.0 or planning_thrust_margin != 1.0:
        planning_params = derated_planning_params(params, planning_isp_margin, planning_thrust_margin)

    for i in range(max_steps):
        current_state = states[-1]
        current_N = N if shrink_horizon_to is None else max(shrink_horizon_to, N - i)

        # Horizon length changed since the last solve -> warm-start
        # guess has the wrong shape, drop it.
        if X_guess is not None and X_guess.shape[1] != current_N + 1:
            X_guess = None
            U_guess = None

        t_solve_start = time.perf_counter()
        try:
            X_opt, U_opt, iters = solve_open_loop_trajectory(
                planning_params, weights, target, current_state, current_N, dt,
                u_prev=u_prev, X_guess=X_guess, U_guess=U_guess,
                eps_r=eps_r, eps_v=eps_v
            )
            solve_times.append(time.perf_counter() - t_solve_start)
            failed = False
        except RuntimeError:
            solve_times.append(time.perf_counter() - t_solve_start)
            logger.warning("MPC solve failed at real step: %d (infeasible) - using fallback control", i)
            failed = True
            iters = 0
            X_opt, U_opt = None, None

        if failed:
            x, y, z = current_state[0:3]
            vx, vy, vz = current_state[3:6]
            mass = current_state[6]
            alpha = current_state[7]
            beta = current_state[8]

            # Same validated closed-form guidance law as
            # simulate_guidance() (margin=1.50, tilt_rate_gain=20.0 -
            # its own defaults) - a real attempt to land, not just
            # "cancel vz and hold position" like the old fallback,
            # which only ever bled fuel near the ground once the NLP
            # started going infeasible under a model mismatch.
            guidance_margin = 1.50
            a_required = vz**2 / (2.0 * max(z, 1.0))
            thrust = mass * (real_params.g + guidance_margin * a_required)

            t_go = 2.0 * max(z, 1.0) / max(abs(vz), 1.0)
            ax_cmd = -(6.0 * x + 4.0 * vx * t_go) / t_go**2
            ay_cmd = -(6.0 * y + 4.0 * vy * t_go) / t_go**2
            desired_fx = mass * ax_cmd
            desired_fy = mass * ay_cmd

            safe_thrust = max(thrust, real_params.min_thrust)
            desired_alpha = desired_fx / safe_thrust
            desired_beta = desired_fy / safe_thrust

            tilt_rate_gain = 20.0
            alpha_rate = tilt_rate_gain * (desired_alpha - alpha)
            beta_rate = tilt_rate_gain * (desired_beta - beta)

            control = clamp_control(np.array([thrust, alpha_rate, beta_rate]), real_params)
        else:
            control = clamp_control(U_opt[:, 0], real_params)

        solve_failed.append(failed)
        iter_counts.append(iters)

        # drag only ever touches the REAL rocket, never the NLP's own
        # planning model above - same idea as wind.
        next_state = rk4_step(current_state, control, real_params, dt, wind, drag)
        next_state = clamp_state_angles(next_state, real_params)
        times.append(times[-1] + dt)
        states.append(next_state)
        controls.append(control)

        u_prev = control

        # Also drop the warm-start guess after any failed solve, not
        # just on a horizon-size change - gives the next solve a real
        # chance at a different answer instead of reusing one that just
        # failed.
        if failed or not warm_start:
            X_guess = None
            U_guess = None
        else:
            X_guess = np.hstack([X_opt[:, 1:], X_opt[:, -1:]])
            U_guess = np.hstack([U_opt[:, 1:], U_opt[:, -1:]])

        if next_state[2] <= 0.0:
            break
        if next_state[6] <= real_params.dry_mass:
            break

    return np.array(times), np.array(states), np.array(controls), iter_counts, solve_failed, solve_times
