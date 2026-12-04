import numpy as np

from rocket_landing.params import VehicleParams
from rocket_landing.controllers.pid import PIDController
from rocket_landing.simulation import (
    simulate,
    simulate_vertical_pid,
    simulate_pid,
    simulate_guidance,
)


def test_simulate_pid_reaches_the_ground_before_running_out_of_steps():
    """A generous scenario (plenty of altitude, full tank) should stop via ground contact, not max_steps."""
    p = VehicleParams()
    state0 = [0.0, 0.0, 200.0, 0.0, 0.0, -20.0, p.initial_mass, 0.0, 0.0]
    pid_vz = PIDController(kp=1500.0, ki=50.0, kd=800.0)
    pid_x = PIDController(kp=500.0, ki=0.0, kd=2000.0)
    pid_y = PIDController(kp=500.0, ki=0.0, kd=2000.0)

    times, states = simulate_pid(state0, pid_vz, pid_x, pid_y, p, dt=0.1, max_steps=5000)

    assert len(times) < 5001
    assert states[-1][2] <= 0.0


def test_simulate_guidance_reaches_the_ground_before_running_out_of_steps():
    p = VehicleParams()
    state0 = [0.0, 0.0, 200.0, 0.0, 0.0, -20.0, p.initial_mass, 0.0, 0.0]

    times, states = simulate_guidance(state0, p, dt=0.1, max_steps=5000)

    assert len(times) < 5001
    assert states[-1][2] <= 0.0


def test_simulate_pid_stops_on_fuel_exhaustion_not_ground_contact():
    """
    A dry_mass set just below initial_mass forces the OTHER stop
    condition almost immediately, without waiting for a real multi-ton
    burn - confirms the m<=dry_mass branch, not the z<=0 branch, is
    what actually stopped this run.
    """
    p = VehicleParams()
    p.dry_mass = p.initial_mass - 50.0
    state0 = [0.0, 0.0, 500.0, 0.0, 0.0, -20.0, p.initial_mass, 0.0, 0.0]
    pid_vz = PIDController(kp=1500.0, ki=50.0, kd=800.0)
    pid_x = PIDController(kp=500.0, ki=0.0, kd=2000.0)
    pid_y = PIDController(kp=500.0, ki=0.0, kd=2000.0)

    times, states = simulate_pid(state0, pid_vz, pid_x, pid_y, p, dt=0.1, max_steps=5000)

    assert states[-1][6] <= p.dry_mass
    assert states[-1][2] > 0.0


def test_simulate_vertical_pid_reaches_the_ground():
    """The superseded single-axis function - x/y stay at 0 throughout by construction."""
    p = VehicleParams()
    state0 = [0.0, 0.0, 200.0, 0.0, 0.0, -20.0, p.initial_mass, 0.0, 0.0]
    pid = PIDController(kp=1500.0, ki=50.0, kd=800.0)

    times, states = simulate_vertical_pid(state0, pid, p, dt=0.1, max_steps=5000)

    assert states[-1][2] <= 0.0
    assert states[-1][0] == 0.0
    assert states[-1][1] == 0.0


def test_simulate_vertical_pid_stops_on_fuel_exhaustion_not_ground_contact():
    """Same dry_mass trick as the simulate_pid case, for this function's own fuel-exhaustion branch."""
    p = VehicleParams()
    p.dry_mass = p.initial_mass - 50.0
    state0 = [0.0, 0.0, 500.0, 0.0, 0.0, -20.0, p.initial_mass, 0.0, 0.0]
    pid = PIDController(kp=1500.0, ki=50.0, kd=800.0)

    times, states = simulate_vertical_pid(state0, pid, p, dt=0.1, max_steps=5000)

    assert states[-1][6] <= p.dry_mass
    assert states[-1][2] > 0.0


def test_simulate_guidance_stops_on_fuel_exhaustion_not_ground_contact():
    """Same dry_mass trick, for simulate_guidance()'s own fuel-exhaustion branch."""
    p = VehicleParams()
    p.dry_mass = p.initial_mass - 50.0
    state0 = [0.0, 0.0, 500.0, 0.0, 0.0, -20.0, p.initial_mass, 0.0, 0.0]

    times, states = simulate_guidance(state0, p, dt=0.1, max_steps=5000)

    assert states[-1][6] <= p.dry_mass
    assert states[-1][2] > 0.0


def test_simulate_open_loop_with_insufficient_thrust_reaches_the_ground_quickly():
    """
    simulate() applies ONE constant control, no feedback at all - a
    thrust well below hover over a short drop should reach the ground
    quickly; also checks the basic (times, states) shape contract.
    """
    p = VehicleParams()
    state0 = np.array([0.0, 0.0, 50.0, 0.0, 0.0, 0.0, p.initial_mass, 0.0, 0.0])
    control = np.array([p.min_thrust, 0.0, 0.0])  # well below hover thrust

    times, states = simulate(state0, control, p, dt=0.1, max_steps=1000)

    assert len(times) == len(states)
    assert np.array_equal(states[0], state0)
    assert states[-1][2] <= 0.0
    assert len(times) < 1000
