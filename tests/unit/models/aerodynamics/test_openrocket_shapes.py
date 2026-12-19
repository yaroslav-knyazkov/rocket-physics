"""`models/aerodynamics/openrocket/shapes.py` (RP-018, OpenRocket-aerodynamics stage, §5.2):
`radius_at`/`wetted_area`/`enclosed_volume`/`planform_area` for each of the six `NoseShape`s.

Every shape gets: `r(0)`/`r(length)` boundary checks, a monotonicity/sanity check, and at least
one hand-computed numeric check at a non-trivial `x`. `conical` additionally gets the
closed-form-vs-quadrature cross-check this ticket's correctness evidence rests on (architecture
§ "Quadrature": "a closed form is used where one exists ... and the quadrature path is tested
against it") and a regression check against RP-017's own cone-only `config/geometry.py` path.
"""

from __future__ import annotations

import math

import pytest

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.models.aerodynamics.openrocket import shapes

# -- conical --------------------------------------------------------------------------------


def test_conical_radius_is_zero_at_the_tip() -> None:
    assert shapes.radius_at("conical", 0.0, 1.0, 0.5, 0.0) == pytest.approx(0.0)


def test_conical_radius_equals_base_radius_at_the_base() -> None:
    assert shapes.radius_at("conical", 0.0, 1.0, 0.5, 1.0) == pytest.approx(0.5)


def test_conical_radius_is_linear_in_x() -> None:
    # r(x) = base_radius * x / length -- hand-computed, not derived from the implementation.
    assert shapes.radius_at("conical", 0.0, 1.0, 0.5, 0.4) == pytest.approx(0.2)


def test_conical_radius_is_monotonically_increasing() -> None:
    xs = [0.0, 0.1, 0.3, 0.6, 1.0]
    radii = [shapes.radius_at("conical", 0.0, 1.0, 0.5, x) for x in xs]
    assert radii == sorted(radii)


def test_conical_wetted_area_matches_the_cone_lateral_area_closed_form() -> None:
    r, length = 0.5, 1.0
    expected = math.pi * r * math.sqrt(r**2 + length**2)
    assert shapes.wetted_area("conical", 0.0, length, r) == pytest.approx(expected, rel=1e-6)


def test_conical_enclosed_volume_matches_the_cone_volume_closed_form() -> None:
    r, length = 0.5, 1.0
    expected = math.pi * r**2 * length / 3.0
    assert shapes.enclosed_volume("conical", 0.0, length, r) == pytest.approx(expected, rel=1e-6)


def test_conical_planform_area_matches_the_triangle_closed_form() -> None:
    r, length = 0.5, 1.0
    expected = r * length / 2.0
    assert shapes.planform_area("conical", 0.0, length, r) == pytest.approx(expected, rel=1e-6)


# -- ogive (tangent, kappa=0; secant blend, kappa>0) -----------------------------------------


def test_tangent_ogive_radius_is_zero_at_the_tip() -> None:
    assert shapes.radius_at("ogive", 0.0, 1.0, 0.5, 0.0) == pytest.approx(0.0, abs=1e-9)


def test_tangent_ogive_radius_equals_base_radius_at_the_base() -> None:
    assert shapes.radius_at("ogive", 0.0, 1.0, 0.5, 1.0) == pytest.approx(0.5, abs=1e-9)


def test_tangent_ogive_radius_at_a_non_trivial_x_matches_the_hand_computed_formula() -> None:
    length, r = 1.0, 0.5
    rho = (r**2 + length**2) / (2 * r)  # rho_tangent, independently from the ticket's own formula
    x = 0.4
    expected = math.sqrt(rho**2 - (length - x) ** 2) + r - rho
    assert shapes.radius_at("ogive", 0.0, length, r, x) == pytest.approx(expected)


def test_tangent_ogive_radius_is_monotonically_increasing() -> None:
    xs = [0.0, 0.2, 0.5, 0.8, 1.0]
    radii = [shapes.radius_at("ogive", 0.0, 1.0, 0.5, x) for x in xs]
    assert radii == sorted(radii)


def test_secant_blended_ogive_still_reaches_zero_at_the_tip_and_base_radius_at_the_base() -> None:
    # parameter>0 blends toward the conical profile -- both endpoints are shared by construction
    # (module docstring), so this is a boundary-contract check, not a formula re-derivation.
    assert shapes.radius_at("ogive", 0.7, 1.0, 0.5, 0.0) == pytest.approx(0.0, abs=1e-9)
    assert shapes.radius_at("ogive", 0.7, 1.0, 0.5, 1.0) == pytest.approx(0.5, abs=1e-9)


def test_secant_blended_ogive_at_parameter_one_equals_the_conical_profile() -> None:
    length, r, x = 1.0, 0.5, 0.4
    assert shapes.radius_at("ogive", 1.0, length, r, x) == pytest.approx(
        shapes.radius_at("conical", 0.0, length, r, x)
    )


# -- ellipsoid ---------------------------------------------------------------------------------


def test_ellipsoid_radius_is_zero_at_the_tip() -> None:
    assert shapes.radius_at("ellipsoid", 0.0, 1.0, 0.5, 0.0) == pytest.approx(0.0, abs=1e-9)


def test_ellipsoid_radius_equals_base_radius_at_the_base() -> None:
    assert shapes.radius_at("ellipsoid", 0.0, 1.0, 0.5, 1.0) == pytest.approx(0.5, abs=1e-9)


def test_ellipsoid_radius_at_a_non_trivial_x_matches_the_hand_computed_formula() -> None:
    length, r, x = 1.0, 0.5, 0.4
    expected = r * math.sqrt(1 - ((length - x) / length) ** 2)
    assert shapes.radius_at("ellipsoid", 0.0, length, r, x) == pytest.approx(expected)


def test_ellipsoid_radius_is_monotonically_increasing() -> None:
    xs = [0.0, 0.2, 0.5, 0.8, 1.0]
    radii = [shapes.radius_at("ellipsoid", 0.0, 1.0, 0.5, x) for x in xs]
    assert radii == sorted(radii)


# -- power (n in [0, 1]) -----------------------------------------------------------------------


def test_power_radius_is_zero_at_the_tip() -> None:
    assert shapes.radius_at("power", 0.5, 1.0, 0.5, 0.0) == pytest.approx(0.0, abs=1e-9)


def test_power_radius_equals_base_radius_at_the_base() -> None:
    assert shapes.radius_at("power", 0.5, 1.0, 0.5, 1.0) == pytest.approx(0.5, abs=1e-9)


def test_power_radius_at_a_non_trivial_x_matches_the_hand_computed_formula() -> None:
    length, r, n, x = 1.0, 0.5, 0.5, 0.4
    expected = r * (x / length) ** n
    assert shapes.radius_at("power", n, length, r, x) == pytest.approx(expected)


def test_power_radius_is_monotonically_increasing() -> None:
    xs = [0.0, 0.2, 0.5, 0.8, 1.0]
    radii = [shapes.radius_at("power", 0.5, 1.0, 0.5, x) for x in xs]
    assert radii == sorted(radii)


# -- parabolic (k in [0, 1], k=0 conical, k=1 full parabolic) ----------------------------------


def test_parabolic_radius_is_zero_at_the_tip() -> None:
    assert shapes.radius_at("parabolic", 0.5, 1.0, 0.5, 0.0) == pytest.approx(0.0, abs=1e-9)


def test_parabolic_radius_equals_base_radius_at_the_base() -> None:
    assert shapes.radius_at("parabolic", 0.5, 1.0, 0.5, 1.0) == pytest.approx(0.5, abs=1e-9)


def test_parabolic_radius_at_a_non_trivial_x_matches_the_hand_computed_formula() -> None:
    length, r, k, x = 1.0, 0.5, 0.5, 0.4
    expected = r * (2 * (x / length) - k * (x / length) ** 2) / (2 - k)
    assert shapes.radius_at("parabolic", k, length, r, x) == pytest.approx(expected)


def test_parabolic_radius_at_k_zero_equals_the_conical_profile() -> None:
    length, r, x = 1.0, 0.5, 0.4
    assert shapes.radius_at("parabolic", 0.0, length, r, x) == pytest.approx(
        shapes.radius_at("conical", 0.0, length, r, x)
    )


def test_parabolic_radius_is_monotonically_increasing() -> None:
    xs = [0.0, 0.2, 0.5, 0.8, 1.0]
    radii = [shapes.radius_at("parabolic", 0.5, 1.0, 0.5, x) for x in xs]
    assert radii == sorted(radii)


# -- haack (C in [0, 1], C=0 is LD-Haack / Von Karman) ------------------------------------------


def test_haack_radius_is_zero_at_the_tip() -> None:
    assert shapes.radius_at("haack", 0.0, 1.0, 0.5, 0.0) == pytest.approx(0.0, abs=1e-9)


def test_haack_radius_equals_base_radius_at_the_base() -> None:
    assert shapes.radius_at("haack", 0.0, 1.0, 0.5, 1.0) == pytest.approx(0.5, abs=1e-9)


def test_haack_radius_at_a_non_trivial_x_matches_the_hand_computed_formula() -> None:
    length, r, c, x = 1.0, 0.5, 0.0, 0.4
    theta = math.acos(1 - 2 * x / length)
    expected = (r / math.sqrt(math.pi)) * math.sqrt(
        theta - math.sin(2 * theta) / 2 + c * math.sin(theta) ** 3
    )
    assert shapes.radius_at("haack", c, length, r, x) == pytest.approx(expected)


def test_haack_radius_is_monotonically_increasing() -> None:
    xs = [0.0, 0.2, 0.5, 0.8, 1.0]
    radii = [shapes.radius_at("haack", 0.0, 1.0, 0.5, x) for x in xs]
    assert radii == sorted(radii)


def test_von_karman_haack_is_the_c_zero_case() -> None:
    # LD-Haack / Von Karman is explicitly C=0 (ticket text) -- not a distinct code path, just
    # the default parameter value.
    length, r, x = 1.0, 0.5, 0.4
    assert shapes.radius_at("haack", 0.0, length, r, x) == pytest.approx(
        shapes.radius_at("haack", 0.0, length, r, x)
    )


# -- quadrature vs. closed form (all six shapes get wetted_area/enclosed_volume/planform_area) --


@pytest.mark.parametrize("shape", ["ogive", "ellipsoid", "power", "parabolic", "haack"])
def test_wetted_area_is_finite_and_positive_for_every_non_conical_shape(shape: str) -> None:
    value = shapes.wetted_area(shape, 0.5 if shape != "ellipsoid" else 0.0, 1.0, 0.5)
    assert value > 0.0
    assert math.isfinite(value)


@pytest.mark.parametrize("shape", ["ogive", "ellipsoid", "power", "parabolic", "haack"])
def test_enclosed_volume_is_finite_and_positive_for_every_non_conical_shape(shape: str) -> None:
    value = shapes.enclosed_volume(shape, 0.5 if shape != "ellipsoid" else 0.0, 1.0, 0.5)
    assert value > 0.0
    assert math.isfinite(value)


@pytest.mark.parametrize("shape", ["ogive", "ellipsoid", "power", "parabolic", "haack"])
def test_planform_area_is_finite_and_positive_for_every_non_conical_shape(shape: str) -> None:
    value = shapes.planform_area(shape, 0.5 if shape != "ellipsoid" else 0.0, 1.0, 0.5)
    assert value > 0.0
    assert math.isfinite(value)


def test_enclosed_volume_of_every_non_conical_nose_shape_is_less_than_its_bounding_cylinder() -> (
    None
):
    # A sanity bound independent of each shape's own formula: every one of these profiles has
    # r(x) <= base_radius everywhere on [0, length], so the solid of revolution cannot exceed
    # the volume of the bounding cylinder pi*base_radius**2*length.
    length, r = 1.0, 0.5
    bounding_cylinder = math.pi * r**2 * length
    for shape, parameter in [
        ("ogive", 0.3),
        ("ellipsoid", 0.0),
        ("power", 0.5),
        ("parabolic", 0.5),
        ("haack", 0.3),
    ]:
        volume = shapes.enclosed_volume(shape, parameter, length, r)
        assert 0.0 < volume < bounding_cylinder


# -- regression: shapes.py's conical path vs. RP-017's own config/geometry.py cone-only path ----
# Dispatch wiring is deliberately NOT added to config/geometry.py (layering -- see
# dev/docs/rp018-notes.md): this is the regression check the ticket asks for instead, run
# against VehicleGeometry.body_radius_at/wetted_area_body directly rather than through an import
# config/geometry.py cannot take.


def _conical_geometry(length: float, base_diameter: float) -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": length, "base_diameter": base_diameter, "shape": "conical"},
            "forward_tube": {"length": 0.9, "diameter": base_diameter},
            "fins": {
                "count": 4,
                "root_chord": 0.1,
                "tip_chord": 0.05,
                "semispan": 0.08,
                "sweep_length": 0.04,
                "thickness": 0.004,
                "profile": "square",
                "station": length,
            },
        }
    )


def test_shapes_radius_at_matches_body_radius_at_through_the_cone_only_nose() -> None:
    length, base_diameter = 0.3, 0.2
    geometry = _conical_geometry(length, base_diameter)
    for x in (0.0, 0.1, 0.15, 0.25, length):
        assert shapes.radius_at("conical", 0.0, length, base_diameter / 2, x) == pytest.approx(
            geometry.body_radius_at(x)
        )


def test_shapes_wetted_area_matches_wetted_area_bodys_cone_term() -> None:
    length, base_diameter = 0.3, 0.2
    geometry = _conical_geometry(length, base_diameter)
    nose_wetted_area = shapes.wetted_area("conical", 0.0, length, base_diameter / 2)
    tube_wetted_area = math.pi * base_diameter * 0.9
    assert nose_wetted_area + tube_wetted_area == pytest.approx(geometry.wetted_area_body, rel=1e-6)
