"""config/rocket.py: Rocket — dry_mass, reference_area, reference_diameter, length, cg_dry,
inertia_dry, geometry, aero (§5.1). `geometry` is a typed `VehicleGeometry` (RP-017) and is the
authority for reference_area/reference_diameter/length -- `_check_declared_references_match_
geometry`'s own cross-check is this file's main addition over RP-004's original version.
"""

import math

import pytest

from rocket_physics.config.rocket import Rocket
from rocket_physics.errors import ConfigError

# sqrt(4 * 0.02 / pi): the true max-body-diameter for a 0.02 m^2 reference area (used by both
# nose.base_diameter and forward_tube.diameter below, so geometry.reference_diameter matches).
_D_REF = math.sqrt(4 * 0.02 / math.pi)


def _make_geometry() -> dict:
    return {
        "nose": {"length": 0.3, "base_diameter": _D_REF, "shape": "conical"},
        "forward_tube": {"length": 0.9, "diameter": _D_REF},
        "fins": {
            "count": 4,
            "root_chord": 0.08,
            "tip_chord": 0.04,
            "semispan": 0.06,
            "sweep_length": 0.03,
            "thickness": 0.003,
            "profile": "square",
            "station": 1.1,
        },
    }


def _make_rocket() -> dict:
    return {
        "dry_mass": 5.0,
        "reference_area": 0.02,
        "reference_diameter": _D_REF,
        "length": 1.2,
        "cg_dry": 0.6,
        "inertia_dry": {"roll": 0.01, "pitch": 1.5, "yaw": 1.5},
        "geometry": _make_geometry(),
        "aero": {"name": "constant"},
    }


def test_a_well_formed_rocket_validates() -> None:
    rocket = Rocket.model_validate(_make_rocket())
    assert rocket.dry_mass == 5.0
    assert rocket.aero.family == "aerodynamics"


def test_rocket_rejects_a_non_positive_dry_mass() -> None:
    data = _make_rocket()
    data["dry_mass"] = 0.0
    with pytest.raises(ConfigError):
        Rocket.validate(data)


def test_rocket_rejects_a_non_positive_reference_diameter() -> None:
    data = _make_rocket()
    data["reference_diameter"] = 0.0
    with pytest.raises(ConfigError):
        Rocket.validate(data)


def test_rocket_round_trips_through_a_plain_dict() -> None:
    rocket = Rocket.model_validate(_make_rocket())
    round_tripped = Rocket.model_validate(rocket.model_dump())
    assert round_tripped == rocket


# -- _check_declared_references_match_geometry (RP-017) -----------------------------------------


def test_a_rocket_whose_declared_references_agree_with_geometry_validates() -> None:
    rocket = Rocket.model_validate(_make_rocket())
    assert rocket.reference_diameter == pytest.approx(rocket.geometry.reference_diameter)
    assert rocket.reference_area == pytest.approx(rocket.geometry.reference_area)
    assert rocket.length == pytest.approx(rocket.geometry.total_length)


def test_rocket_rejects_a_reference_diameter_that_disagrees_with_geometry() -> None:
    data = _make_rocket()
    data["reference_diameter"] = _D_REF * 10  # ~10x off, like the discovery-work bug class
    with pytest.raises(ConfigError) as exc_info:
        Rocket.validate(data)
    message = str(exc_info.value)
    assert "reference_diameter" in message
    assert str(data["reference_diameter"]) in message
    assert str(_D_REF) in message  # geometry-derived value


def test_rocket_rejects_a_reference_area_that_disagrees_with_geometry() -> None:
    data = _make_rocket()
    data["reference_area"] = 0.2  # 10x off vs geometry's true ~0.02
    with pytest.raises(ConfigError) as exc_info:
        Rocket.validate(data)
    message = str(exc_info.value)
    assert "reference_area" in message
    assert str(data["reference_area"]) in message
    assert "0.02" in message  # geometry-derived value, declared to loads as near-exact 0.02


def test_rocket_rejects_a_length_that_disagrees_with_geometry() -> None:
    data = _make_rocket()
    data["length"] = 2.4  # geometry's nose + forward_tube sums to 1.2, not 2.4
    with pytest.raises(ConfigError) as exc_info:
        Rocket.validate(data)
    message = str(exc_info.value)
    assert "length" in message
    assert str(data["length"]) in message
    assert "1.2" in message  # geometry-derived total_length
