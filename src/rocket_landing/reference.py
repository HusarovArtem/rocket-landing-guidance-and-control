import numpy as np

class LandingTarget:
    """
    What a successful landing means, as plain numbers - not how to get
    there (that's the controller's job). A soft landing means: position
    at the pad (origin, matching docs/assumptions.md's coordinate
    convention) and velocity zero. Mass is deliberately not part of the
    target - fuel remaining is a constraint, not a goal.
    """

    def __init__(self):
        self.position = np.array([0.0, 0.0, 0.0])
        self.velocity = np.array([0.0, 0.0, 0.0])
