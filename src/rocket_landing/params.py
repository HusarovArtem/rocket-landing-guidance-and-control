import math

import yaml

class VehicleParams:
    """
    Physical constants and limits for the (educational, not real)
    rocket stage used throughout this project - picked so the engine
    can plausibly slow the rocket down and land it softly.
    """

    def __init__(self, config_path=None):
        # ------ Mass properties --------------------------------------
        self.initial_mass = 25000.0  # kg, at the start of the landing burn
        self.dry_mass = 20000.0      # kg, with zero fuel left - hard floor
                                      # (5000 kg / 20% landing-burn fuel
                                      # reserve - real reusable boosters carry
                                      # a deliberate reserve for exactly this
                                      # phase, not just the bare minimum;
                                      # directly targets the fuel-exhaustion-
                                      # near-pad failure mode measured under
                                      # engine mismatch, step 48)

        # ------ Engine -------------------------------------------------
        self.isp = 300.0       # s, specific impulse: thrust per kg/s burned
        self.g0 = 9.80665      # m/s^2, fixed constant used only in the mass-flow eq.
        self.max_thrust = 650000.0  # N (was 400000, then 450000 - sized so
                                     # the worst Monte Carlo corner (200m
                                     # lateral offset, -80 m/s fall, -10%
                                     # real-engine thrust) still has enough
                                     # braking authority once the guidance
                                     # law's margin and horizontal-tilt
                                     # thrust loss are accounted for;
                                     # thrust-to-weight is ~2.6 at full tank,
                                     # ~3.3 at dry mass - in line with real
                                     # reusable-booster landing burns, not
                                     # an arbitrarily large number)
        self.min_thrust = 150000.0  # N, engine can't throttle below this

        # ------ Gravity acting on the rocket's motion -------------------
        self.g = 9.80665  # m/s^2 (same value as g0, kept separate on purpose:
                           # engine formula vs. environment)

        # ------ Thrust-vector steering limits ----------------------------
        self.max_tilt_angle = math.radians(20.0)  # rad, max tilt from straight up
        self.max_tilt_rate = 1.0  # rad/s, max gimbal swing speed (~57 deg/s -
                                   # was 0.5 (~29 deg/s); measured to make the
                                   # MPC NLP needlessly stiff near touchdown
                                   # (step 50 regression: 286 avg IPOPT
                                   # iterations, ~23 min/solve, missed the
                                   # touchdown-speed bar) - still a real,
                                   # meaningful rate limit (0.35s for a full
                                   # sweep), not back to "instant"

        # ------ Aerodynamics (only applied when drag=True is passed) -----
        self.rho = 1.225             # kg/m^3, sea-level air density (const.)
        self.drag_coefficient = 0.8  # unitless, rough cylinder-body estimate
        self.reference_area = 7.07   # m^2, cross-section (~3m-wide cylinder)

        if config_path is not None:
            self._load_from_yaml(config_path)

    def _load_from_yaml(self, config_path):
        """
        Overrides whichever of the __init__ defaults above are present
        in the YAML file at config_path; anything not mentioned keeps
        its hardcoded default. max_tilt_angle_deg/max_tilt_rate are
        given in human units (degrees / rad per second) in the YAML,
        converted here to match the internal radians representation.
        """
        with open(config_path) as f:
            data = yaml.safe_load(f)

        if "initial_mass" in data:
            self.initial_mass = data["initial_mass"]
        if "dry_mass" in data:
            self.dry_mass = data["dry_mass"]
        if "isp" in data:
            self.isp = data["isp"]
        if "g0" in data:
            self.g0 = data["g0"]
        if "max_thrust" in data:
            self.max_thrust = data["max_thrust"]
        if "min_thrust" in data:
            self.min_thrust = data["min_thrust"]
        if "g" in data:
            self.g = data["g"]
        if "max_tilt_angle_deg" in data:
            self.max_tilt_angle = math.radians(data["max_tilt_angle_deg"])
        if "max_tilt_rate" in data:
            self.max_tilt_rate = data["max_tilt_rate"]
        if "rho" in data:
            self.rho = data["rho"]
        if "drag_coefficient" in data:
            self.drag_coefficient = data["drag_coefficient"]
        if "reference_area" in data:
            self.reference_area = data["reference_area"]
