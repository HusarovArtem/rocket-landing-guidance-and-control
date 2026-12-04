import pytest

from rocket_landing.controllers.pid import PIDController


def test_pure_proportional_term():
    """kp=2 on error=3 -> exactly 6.0, with ki=kd=0 contributing nothing."""
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0)

    assert pid.compute(error=3.0, dt=0.1) == pytest.approx(6.0)


def test_integral_term_accumulates_across_calls():
    """
    Two calls with error=2, dt=0.1 and ki=1 (kp=kd=0): the integral is
    a running SUM, so the second call's output must reflect BOTH steps
    (2*0.1 + 2*0.1 = 0.4), not just the latest one.
    """
    pid = PIDController(kp=0.0, ki=1.0, kd=0.0)

    pid.compute(error=2.0, dt=0.1)
    second = pid.compute(error=2.0, dt=0.1)

    assert second == pytest.approx(0.4)


def test_derivative_term_is_zero_on_the_very_first_call():
    """
    No previous error exists yet on the first call (prev_error is
    None), so the D term must be exactly 0 - NOT kd*error/dt, which
    would spike the output on step 1 of every run.
    """
    pid = PIDController(kp=0.0, ki=0.0, kd=5.0)

    assert pid.compute(error=10.0, dt=0.1) == pytest.approx(0.0)


def test_derivative_term_uses_the_real_difference_on_the_second_call():
    """From error 10 to 16 over dt=0.1, kd=1: (16-10)/0.1 = 60.0 exactly."""
    pid = PIDController(kp=0.0, ki=0.0, kd=1.0)

    pid.compute(error=10.0, dt=0.1)
    second = pid.compute(error=16.0, dt=0.1)

    assert second == pytest.approx(60.0)
