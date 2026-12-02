class PIDController:
    """
    Generic PID controller, no rocket-specific knowledge at all: call
    compute(error, dt) every step and get back one correction number.

        P: kp * error                       - react to the error now
        I: ki * (running sum of error * dt)  - remove steady leftover
                                                error P alone can't fix
        D: kd * d(error)/dt                  - damp against overshoot
    """

    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0.0
        self.prev_error = None  # None = no previous call yet, skip D term

    def compute(self, error, dt):
        self.integral += error * dt

        if self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt

        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative
