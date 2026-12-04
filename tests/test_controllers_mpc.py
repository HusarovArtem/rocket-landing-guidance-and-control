import copy

import casadi as ca
import numpy as np
import pytest

from rocket_landing.params import VehicleParams
from rocket_landing.reference import LandingTarget
from rocket_landing.dynamics import dynamics
from rocket_landing.controllers.mpc import (
    casadi_dynamics,
    MpcWeights,
    stage_cost,
    terminal_cost,
    derated_planning_params,
    solve_open_loop_trajectory,
)


def _casadi_dynamics_function(params):
    state_sym = ca.MX.sym("x", 9)
    control_sym = ca.MX.sym("u", 3)
    return ca.Function(
        "f", [state_sym, control_sym], [casadi_dynamics(state_sym, control_sym, params)]
    )


@pytest.mark.parametrize(
    "state, control",
    [
        # Hover: thrust exactly cancels gravity, no tilt.
        ([0.0, 0.0, 500.0, 0.0, 0.0, 0.0, 25000.0, 0.0, 0.0],
         [25000.0 * 9.80665, 0.0, 0.0]),
        # Nonzero alpha tilt.
        ([0.0, 0.0, 500.0, 1.0, 0.0, -5.0, 25000.0, 0.2, 0.0],
         [300000.0, 0.1, 0.0]),
        # Nonzero alpha AND beta tilt.
        ([10.0, -5.0, 300.0, 2.0, -1.0, -10.0, 24000.0, 0.1, -0.15],
         [400000.0, -0.05, 0.08]),
    ],
)
def test_casadi_dynamics_matches_plain_dynamics_exactly(state, control):
    """
    This is the cross-implementation correctness gate rozdzial_07_mpc.md
    only claims informally ("numerically matches dynamics.py exactly")
    - this test is what actually backs that claim, on the same 3 cases
    the thesis names (hover + two tilted cases).
    """
    p = VehicleParams()
    f = _casadi_dynamics_function(p)

    casadi_result = np.array(f(state, control)).flatten()
    plain_result = dynamics(np.array(state), np.array(control), p)

    assert casadi_result == pytest.approx(plain_result, abs=1e-9)


def test_stage_cost_sums_each_weighted_term_correctly():
    p_target = LandingTarget()
    weights = MpcWeights()

    state = np.array([3.0, 0.0, 4.0, 1.0, 0.0, 2.0, 25000.0, 0.0, 0.0])
    control = np.array([300000.0, 0.0, 0.0])
    control_prev = np.array([300000.0, 0.0, 0.0])
    t_go = 10.0

    position_error = state[0:3] - p_target.position  # [3,0,4] -> sumsqr 25
    velocity_error = state[3:6] - p_target.velocity  # [1,0,2] -> sumsqr 5
    delta_u = control - control_prev  # zero

    expected = (
        weights.Qr * 25.0
        + weights.Qv * 5.0
        + weights.R * float(np.sum(control**2))
        + weights.S * float(np.sum(delta_u**2))
        # Qzem is 0.0 by default -> zero contribution
    )

    cost = stage_cost(state, control, control_prev, p_target, weights, t_go)

    assert float(cost) == pytest.approx(expected)


def test_stage_cost_qzem_term_is_exercised_when_nonzero():
    """
    Qzem is 0.0 everywhere else in the project, so this is the only
    test that actually evaluates that branch of the cost formula.
    """
    target = LandingTarget()
    weights = MpcWeights()
    weights.Qzem = 2.0

    state = np.array([6.0, 8.0, 100.0, 1.0, 0.0, -5.0, 25000.0, 0.0, 0.0])
    control = np.array([300000.0, 0.0, 0.0])
    control_prev = control.copy()
    t_go = 4.0

    pos_xy_error = state[0:2] - target.position[0:2]  # [6, 8]
    vel_xy_error = state[3:5] - target.velocity[0:2]  # [1, 0]
    zem_xy = pos_xy_error + vel_xy_error * t_go  # [6+4, 8+0] = [10, 8]
    expected_zem_cost = weights.Qzem * float(np.sum(zem_xy**2)) / t_go**2

    cost_with_zem = stage_cost(state, control, control_prev, target, weights, t_go)

    weights_no_zem = MpcWeights()
    cost_without_zem = stage_cost(state, control, control_prev, target, weights_no_zem, t_go)

    assert float(cost_with_zem) - float(cost_without_zem) == pytest.approx(expected_zem_cost)


def test_terminal_cost_matches_hand_computed_value():
    target = LandingTarget()
    weights = MpcWeights()

    state = np.array([3.0, 0.0, 4.0, 1.0, 0.0, 2.0, 24500.0, 0.0, 0.0])
    initial_mass = 25000.0

    position_error = state[0:3] - target.position  # sumsqr = 25
    velocity = state[3:6]  # sumsqr = 5
    expected = (
        weights.Qf * 25.0
        + weights.Qf * 5.0
        + weights.w_m * (initial_mass - state[6])
    )

    cost = terminal_cost(state, initial_mass, target, weights)

    assert float(cost) == pytest.approx(expected)


def test_mpc_weights_load_from_yaml_overrides_only_qv(tmp_path):
    config_path = tmp_path / "qv_only.yaml"
    config_path.write_text("Qv: 9.5\n")

    weights = MpcWeights(config_path=str(config_path))
    defaults = MpcWeights()

    assert weights.Qv == 9.5
    assert weights.Qr == defaults.Qr
    assert weights.R == defaults.R
    assert weights.S == defaults.S
    assert weights.Qf == defaults.Qf
    assert weights.w_m == defaults.w_m
    assert weights.slack_penalty == defaults.slack_penalty
    assert weights.Qzem == defaults.Qzem


def test_derated_planning_params_is_a_distinct_copy_with_scaled_fields():
    p = VehicleParams()

    derated = derated_planning_params(p, isp_margin=0.85, thrust_margin=0.9)

    assert derated is not p
    assert derated.isp == pytest.approx(p.isp * 0.85)
    assert derated.max_thrust == pytest.approx(p.max_thrust * 0.9)
    assert derated.dry_mass == p.dry_mass
    assert derated.g == p.g


def test_derated_planning_params_default_margins_are_still_a_distinct_copy():
    """margin=1.0 for both -> numerically unchanged, but still NOT the same object."""
    p = VehicleParams()

    derated = derated_planning_params(p)

    assert derated is not p
    assert derated.isp == p.isp
    assert derated.max_thrust == p.max_thrust


@pytest.mark.slow
def test_solve_open_loop_trajectory_short_horizon_matches_initial_state():
    """
    A SHORT solve (N=8, not the production N=240) just to exercise
    build_mpc_nlp()/add_state_and_actuator_constraints()/the real
    IPOPT call without paying for a full-length NLP - checks it
    returns without raising and that the solved X_opt still pins the
    given initial state exactly, as build_mpc_nlp()'s own constraint
    requires.
    """
    p = VehicleParams()
    weights = MpcWeights()
    target = LandingTarget()
    x0 = np.array([0.0, 0.0, 100.0, 0.0, 0.0, -10.0, p.initial_mass, 0.0, 0.0])

    X_opt, U_opt, iters = solve_open_loop_trajectory(p, weights, target, x0, N=20, dt=0.1)

    assert X_opt[:, 0] == pytest.approx(x0)
    assert U_opt.shape == (3, 20)
