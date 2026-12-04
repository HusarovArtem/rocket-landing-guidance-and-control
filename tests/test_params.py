import math
from pathlib import Path

import pytest

from rocket_landing.params import VehicleParams

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_defaults_match_hardcoded_values():
    """Spot-check a couple of the headline defaults, not every field."""
    p = VehicleParams()

    assert p.initial_mass == 25000.0
    assert p.max_thrust == 650000.0


def test_load_from_yaml_overrides_only_the_fields_present(tmp_path):
    """
    rozdzial_08_metodyka.md's methodology chapter claims the loader
    "overrides only the fields present, the rest keep their default" -
    this is the test that actually locks that contract in place, using
    a throwaway YAML with only 2 of the ~12 fields set.
    """
    config_path = tmp_path / "partial_override.yaml"
    config_path.write_text("max_thrust: 999000.0\nmax_tilt_angle_deg: 33.0\n")

    p = VehicleParams(config_path=str(config_path))
    defaults = VehicleParams()

    assert p.max_thrust == 999000.0
    assert p.max_tilt_angle == pytest.approx(math.radians(33.0))

    # Everything else must still be the hardcoded default.
    assert p.initial_mass == defaults.initial_mass
    assert p.dry_mass == defaults.dry_mass
    assert p.isp == defaults.isp
    assert p.g0 == defaults.g0
    assert p.min_thrust == defaults.min_thrust
    assert p.g == defaults.g
    assert p.max_tilt_rate == defaults.max_tilt_rate
    assert p.rho == defaults.rho
    assert p.drag_coefficient == defaults.drag_coefficient
    assert p.reference_area == defaults.reference_area


def test_load_from_yaml_overrides_the_remaining_fields_too(tmp_path):
    """
    The first override test only exercises max_thrust/max_tilt_angle_deg
    (to keep that test's "rest keeps default" assertion readable) -
    this one covers the other 4 overridable branches
    (max_tilt_rate/rho/drag_coefficient/reference_area) that would
    otherwise never run.
    """
    config_path = tmp_path / "other_overrides.yaml"
    config_path.write_text(
        "max_tilt_rate: 0.7\nrho: 1.1\ndrag_coefficient: 0.5\nreference_area: 9.0\n"
    )

    p = VehicleParams(config_path=str(config_path))

    assert p.max_tilt_rate == 0.7
    assert p.rho == 1.1
    assert p.drag_coefficient == 0.5
    assert p.reference_area == 9.0


def test_real_config_files_parse_without_error():
    """
    Smoke test, not an equality check: the two reference config files
    have legitimately drifted from the current __init__ defaults as
    params.py evolved (e.g. dry_mass/max_thrust/Qv were tuned in later
    steps) - this test only guards against the YAML itself becoming
    unparsable or referencing a field name `_load_from_yaml` no longer
    recognizes, not against the numbers matching current defaults.
    """
    VehicleParams(config_path=str(REPO_ROOT / "configs" / "vehicle_nominal.yaml"))
