import numpy as np
import casadi as ca

from rocket_landing.controllers.mpc import (
    casadi_dynamics, build_mpc_nlp, add_state_and_actuator_constraints,
    MpcWeights, simulate_mpc,
)
from rocket_landing.dynamics import dynamics
from rocket_landing.params import VehicleParams
from rocket_landing.reference import LandingTarget

params = VehicleParams()

# --- Test 1: casadi_dynamics() still matches the real dynamics() ----------
# (the function changed shape - from 7 to 9 states, control re-read from
# state instead of control - this re-checks it's still the SAME physics,
# same spirit as the original step-32 check when casadi_dynamics was
# first written)
state_sample = np.array([10.0, -5.0, 300.0, 2.0, -1.0, -20.0, 24000.0, 0.1, -0.05])
control_sample = np.array([200000.0, 0.2, -0.1])  # thrust, alpha_rate, beta_rate

x_sym = ca.MX.sym("x", 9)
u_sym = ca.MX.sym("u", 3)
casadi_expr = casadi_dynamics(x_sym, u_sym, params)
casadi_fn = ca.Function("casadi_fn", [x_sym, u_sym], [casadi_expr])
casadi_result = np.array(casadi_fn(state_sample, control_sample)).flatten()

real_result = dynamics(state_sample, control_sample, params)

max_diff = np.max(np.abs(casadi_result - real_result))
print("Test 1 - casadi_dynamics vs dynamics.py, max abs difference:", max_diff,
      "(expect ~0, e.g. < 1e-9)")

# --- Test 2: alpha_rate gets pinned to max_tilt_rate, not beyond -----------
x0 = np.array([0.0, 0.0, 100.0, 0.0, 0.0, 0.0, 25000.0, 0.0, 0.0])
opti, X, U = build_mpc_nlp(params, N=1, dt=0.1)
add_state_and_actuator_constraints(opti, X, U, params)
opti.subject_to(X[:, 0] == x0)
opti.minimize(-U[1, 0])  # "maximize alpha_rate" == minimize its negative
opti.set_initial(X, np.tile(x0.reshape(-1, 1), (1, 2)))
opti.set_initial(U, np.array([[params.min_thrust], [0.0], [0.0]]))
opti.solver("ipopt", {"print_time": False}, {"print_level": 0})
sol = opti.solve()
print("Test 2 - alpha_rate found:", sol.value(U[1, 0]),
      "| limit (max_tilt_rate):", params.max_tilt_rate)

# --- Test 3 (NEW): the tilt ANGLE itself stays pinned to max_tilt_angle,
# even over a horizon long enough that the RATE limit alone would let it
# drift past that (N=50, dt=0.1 -> 5s of swinging at max_tilt_rate=0.5
# rad/s would reach 2.5 rad if nothing else stopped it - max_tilt_angle
# is ~0.349 rad, so this only passes if the NEW state constraint from
# Block 4 is actually there and working).
opti2, X2, U2 = build_mpc_nlp(params, N=50, dt=0.1)
add_state_and_actuator_constraints(opti2, X2, U2, params)
opti2.subject_to(X2[:, 0] == x0)
opti2.minimize(-X2[7, 50])  # "maximize final alpha"
opti2.set_initial(X2, np.tile(x0.reshape(-1, 1), (1, 51)))
opti2.set_initial(U2, np.tile(np.array([[params.min_thrust], [params.max_tilt_rate], [0.0]]), (1, 50)))
opti2.solver("ipopt", {"print_time": False}, {"print_level": 0})
sol2 = opti2.solve()
print("Test 3 - final alpha found:", sol2.value(X2[7, 50]),
      "| limit (max_tilt_angle):", params.max_tilt_angle)

# --- Test 4: full closed-loop MPC run with the new 9-state model, a few
# real steps - just confirms simulate_mpc() runs end to end with no
# crash, alpha actually moves (not frozen at 0), and stays within bounds.
weights = MpcWeights()
target = LandingTarget()
state0 = np.array([100.0, 50.0, 500.0, 0.0, 0.0, -50.0, 25000.0, 0.0, 0.0])
N = 30
dt = 0.1

times, states, controls, iter_counts, solve_failed, solve_times = simulate_mpc(
    state0, params, weights, target, N, dt, max_steps=5
)

print("\nTest 4 - real steps taken:", len(controls))
print("Real states (x, y, alpha, beta, mass):")
for i, s in enumerate(states):
    print(f"    i={i}: x={s[0]:7.3f} y={s[1]:7.3f} alpha={s[7]:8.5f} beta={s[8]:8.5f} mass={s[6]:9.3f}")

print("Controls ACTUALLY applied (thrust, alpha_rate, beta_rate):")
for i, c in enumerate(controls):
    print(f"    i={i}: thrust={c[0]:10.3f} alpha_rate={c[1]:8.5f} beta_rate={c[2]:8.5f}")

alpha_moved = np.any(np.abs(states[:, 7]) > 1e-9)
within_bounds = np.all(np.abs(states[:, 7]) <= params.max_tilt_angle + 1e-6) and \
                 np.all(np.abs(states[:, 8]) <= params.max_tilt_angle + 1e-6)
print("alpha actually moved away from 0:", alpha_moved, "| stayed within max_tilt_angle:", within_bounds)
print("any solver failures in these 5 steps:", any(solve_failed))
