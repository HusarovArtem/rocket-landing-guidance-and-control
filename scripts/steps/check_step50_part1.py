
import numpy as np

from rocket_landing.actuators import clamp_control, clamp_state_angles
from rocket_landing.controllers.pid import PIDController
from rocket_landing.integrators import rk4_step
from rocket_landing.params import VehicleParams
from rocket_landing.simulation import simulate_pid

p = VehicleParams()

print("--- Test 1: hover, zero rate commanded -> alpha/beta stay at 0 forever ---")
state = np.array([0.0, 0.0, 500.0, 0.0, 0.0, 0.0, p.initial_mass, 0.0, 0.0])
hover_thrust = p.initial_mass * p.g
control = clamp_control(np.array([hover_thrust, 0.0, 0.0]), p)
for _ in range(20):
    state = rk4_step(state, control, p, 0.1)
    state = clamp_state_angles(state, p)
print(f"alpha={state[7]:.6f}, beta={state[8]:.6f} (expect both exactly 0.0)")
print(f"z={state[2]:.4f} (expect ~500.0, pure hover, no drift)")

print("\n--- Test 2: max rate commanded for a long time -> alpha ramps up then "
      "SATURATES at max_tilt_angle (mechanical stop) ---")
state = np.array([0.0, 0.0, 500.0, 0.0, 0.0, 0.0, p.initial_mass, 0.0, 0.0])
control = clamp_control(np.array([hover_thrust, 10.0, 0.0]), p)  # 10 rad/s requested, way over the limit
# max_tilt_angle (0.349 rad) / max_tilt_rate (0.5 rad/s) = ~0.70s to reach
# the stop - so check an EARLY point (0.3s, still ramping) and a LATE
# point (5.0s, long since saturated), not 1.0s (which is already past the
# ~0.70s saturation point and would just show the same clamped value).
alpha_after_0_3s = None
for i in range(50):  # 5 seconds @ dt=0.1
    state = rk4_step(state, control, p, 0.1)
    state = clamp_state_angles(state, p)
    if i == 2:  # after 0.3s (3 steps)
        alpha_after_0_3s = state[7]
print(f"alpha after 0.3s = {alpha_after_0_3s:.6f} rad "
      f"(expect ~= max_tilt_rate * 0.3s = {p.max_tilt_rate * 0.3:.6f}, "
      f"since that's still below max_tilt_angle={p.max_tilt_angle:.6f} - not saturated yet)")
print(f"alpha after 5.0s = {state[7]:.6f} rad "
      f"(expect EXACTLY max_tilt_angle = {p.max_tilt_angle:.6f}, saturated - "
      f"reached around t ~= max_tilt_angle/max_tilt_rate = "
      f"{p.max_tilt_angle / p.max_tilt_rate:.3f}s)")

print("\n--- Test 3: full nominal PID landing with the new rate-limited "
      "actuator (compare against the pre-step-50 baseline: pos_err=30.58m, "
      "touchdown=10.83 m/s, fuel=1772.47kg) ---")
pid_vz = PIDController(kp=1500.0, ki=50.0, kd=800.0)
pid_x = PIDController(kp=500.0, ki=0.0, kd=2000.0)
pid_y = PIDController(kp=500.0, ki=0.0, kd=2000.0)
state0 = np.array([100.0, 50.0, 500.0, 0.0, 0.0, -50.0, p.initial_mass, 0.0, 0.0])
times, states = simulate_pid(state0, pid_vz, pid_x, pid_y, p, dt=0.05)
final = states[-1]
print(f"flight_time_s={times[-1]:.2f}")
print(f"position_error_m={np.linalg.norm(final[0:3]):.2f} (pre-step-50 baseline: 30.58)")
print(f"touchdown_speed_mps={np.linalg.norm(final[3:6]):.2f} (pre-step-50 baseline: 10.83)")
print(f"fuel_used_kg={p.initial_mass - final[6]:.2f} (pre-step-50 baseline: 1772.47)")
print(f"final alpha={final[7]:.4f}, beta={final[8]:.4f} "
      f"(sanity check: should be small, within +-max_tilt_angle={p.max_tilt_angle:.4f})")
