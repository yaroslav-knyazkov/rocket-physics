"""config/geometry.py: VehicleGeometry + its five component models (RP-017,
OpenRocket-aerodynamics stage). Every derived property against a hand-computed value; every
validation rule with an accepting case and a rejecting case.
"""

from __future__ import annotations

import math

import pytest

from rocket_physics.config.geometry import (
    BodyTube,
    FinSet,
    LaunchLug,
    NoseCone,
    Transition,
    VehicleGeometry,
)
from rocket_physics.errors import ConfigError

# -- Fixture A: nose + forward_tube + fins only (no mid_transition/aft_tube/tail_transition) ---
# r = base_diameter/2 = 0.1, L = nose.length = 0.3


def _geometry_a(**overrides: object) -> dict:
    data: dict = {
        "nose": {"length": 0.3, "base_diameter": 0.2, "shape": "conical"},
        "forward_tube": {"length": 0.9, "diameter": 0.2},
        "fins": {
            "count": 4,
            "root_chord": 0.1,
            "tip_chord": 0.05,
            "semispan": 0.08,
            "sweep_length": 0.04,
            "thickness": 0.004,
            "profile": "square",
            "station": 1.0,
        },
    }
    data.update(overrides)
    return data


# -- Fixture B: full stack -- nose, forward_tube, mid_transition, aft_tube, tail_transition -----


def _geometry_b(**overrides: object) -> dict:
    data: dict = {
        "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
        "forward_tube": {"length": 0.3, "diameter": 0.1},
        "mid_transition": {"length": 0.1, "fore_diameter": 0.1, "aft_diameter": 0.08},
        "aft_tube": {"length": 0.2, "diameter": 0.08},
        "tail_transition": {"length": 0.05, "fore_diameter": 0.06, "aft_diameter": 0.04},
        "fins": {
            "count": 3,
            "root_chord": 0.1,
            "tip_chord": 0.03,
            "semispan": 0.05,
            "sweep_length": 0.02,
            "thickness": 0.002,
            "profile": "rounded",
            "station": 0.25,
        },
    }
    data.update(overrides)
    return data


# -- body_components / max_body_diameter / reference_diameter / reference_area -----------------


def test_body_components_lists_present_components_in_order_skipping_none_slots() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert [type(c).__name__ for c in geometry.body_components] == ["NoseCone", "BodyTube"]


def test_body_components_includes_every_present_transition_and_tube() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_b())
    assert [type(c).__name__ for c in geometry.body_components] == [
        "NoseCone",
        "BodyTube",
        "Transition",
        "BodyTube",
        "Transition",
    ]


def test_max_body_diameter_is_the_largest_of_every_component_diameter() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.max_body_diameter == pytest.approx(0.2)


def test_max_body_diameter_considers_transition_fore_and_aft_diameters() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_b())
    # nose/forward_tube/mid_transition.fore all 0.1; the rest are smaller.
    assert geometry.max_body_diameter == pytest.approx(0.1)


def test_reference_diameter_equals_max_body_diameter() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.reference_diameter == geometry.max_body_diameter


def test_reference_area_is_pi_over_4_times_diameter_squared() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.reference_area == pytest.approx(math.pi / 4 * 0.2**2)


# -- total_length / fineness_ratio / nose_fineness_ratio / base_diameter -----------------------


def test_total_length_sums_body_component_lengths_excluding_fins() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.total_length == pytest.approx(1.2)  # 0.3 + 0.9


def test_total_length_sums_all_five_body_components_when_present() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_b())
    assert geometry.total_length == pytest.approx(0.85)  # 0.2+0.3+0.1+0.2+0.05


def test_fineness_ratio_is_total_length_over_max_body_diameter() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.fineness_ratio == pytest.approx(1.2 / 0.2)


def test_nose_fineness_ratio_is_nose_length_over_nose_base_diameter() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.nose_fineness_ratio == pytest.approx(0.3 / 0.2)


def test_base_diameter_is_the_aft_most_diameter_of_the_last_body_component() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.base_diameter == pytest.approx(0.2)  # forward_tube.diameter


def test_base_diameter_follows_a_boattailing_tail_transition() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_b())
    assert geometry.base_diameter == pytest.approx(0.04)  # tail_transition.aft_diameter


# -- wetted_area_body: cone + tube closed forms (fixture A), full stack (fixture B) -------------


def test_wetted_area_body_sums_the_nose_cone_and_tube_lateral_areas() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    r, length = 0.1, 0.3
    nose_area = math.pi * r * math.sqrt(r**2 + length**2)
    tube_area = math.pi * 0.2 * 0.9
    assert geometry.wetted_area_body == pytest.approx(nose_area + tube_area)


def test_wetted_area_body_sums_every_component_in_the_full_stack() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_b())

    def cone(r: float, length: float) -> float:
        return math.pi * r * math.sqrt(r**2 + length**2)

    def tube(d: float, length: float) -> float:
        return math.pi * d * length

    def frustum(d_f: float, d_b: float, length: float) -> float:
        l_slant = math.sqrt(length**2 + ((d_f - d_b) / 2) ** 2)
        return math.pi * (d_f + d_b) / 2 * l_slant

    expected = (
        cone(0.05, 0.2)
        + tube(0.1, 0.3)
        + frustum(0.1, 0.08, 0.1)
        + tube(0.08, 0.2)
        + frustum(0.06, 0.04, 0.05)
    )
    assert geometry.wetted_area_body == pytest.approx(expected)


# -- fin-derived properties ----------------------------------------------------------------------


def test_wetted_area_fins_counts_both_sides_of_every_fin() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.wetted_area_fins == pytest.approx(2 * 4 * (0.1 + 0.05) / 2 * 0.08)


def test_fin_frontal_area_is_count_times_thickness_times_semispan() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.fin_frontal_area == pytest.approx(4 * 0.004 * 0.08)


def test_mean_aerodynamic_chord_is_the_average_of_root_and_tip_chord() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.mean_aerodynamic_chord == pytest.approx((0.1 + 0.05) / 2)


def test_fin_area_is_one_fin_one_side() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.fin_area == pytest.approx((0.1 + 0.05) / 2 * 0.08)


def test_fin_root_radius_reads_the_body_radius_at_the_fin_station() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    # station=1.0 lies inside forward_tube (constant diameter 0.2) -> radius 0.1
    assert geometry.fin_root_radius == pytest.approx(0.1)


def test_leading_edge_sweep_angle_is_atan_of_sweep_over_semispan() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.leading_edge_sweep_angle == pytest.approx(math.atan(0.04 / 0.08))


def test_midchord_sweep_angle_accounts_for_the_chord_taper() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    expected = math.atan((0.04 + (0.05 - 0.1) / 2) / 0.08)
    assert geometry.midchord_sweep_angle == pytest.approx(expected)


# -- body_radius_at: nose linear taper, constant tube, linear transition interpolation ----------


def test_body_radius_at_tapers_linearly_through_the_nose() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    # nose: base_diameter=0.2 (r=0.1), length=0.3 -- at x=0.15 (halfway), r should be half of 0.1.
    assert geometry.body_radius_at(0.15) == pytest.approx(0.05)


def test_body_radius_at_is_constant_through_a_body_tube() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.body_radius_at(0.5) == pytest.approx(0.1)
    assert geometry.body_radius_at(1.2) == pytest.approx(0.1)  # aft-most boundary


def test_body_radius_at_interpolates_linearly_inside_a_transition() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_b())
    # mid_transition spans x in [0.5, 0.6]: fore_r=0.05, aft_r=0.04 -- midpoint x=0.55 -> 0.045.
    assert geometry.body_radius_at(0.55) == pytest.approx(0.045)


def test_body_radius_at_raises_for_an_x_outside_the_body_stack() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    with pytest.raises(ValueError):
        geometry.body_radius_at(10.0)


# -- rule 1: nose.base_diameter must match forward_tube.diameter --------------------------------


def test_a_nose_that_matches_its_forward_tube_diameter_validates() -> None:
    VehicleGeometry.validate(_geometry_a())


def test_a_nose_that_does_not_match_its_forward_tube_diameter_is_rejected() -> None:
    data = _geometry_a()
    data["forward_tube"] = {"length": 0.9, "diameter": 0.25}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


# -- rule 2: transition continuity ---------------------------------------------------------------


def test_a_mid_transition_matching_the_forward_tube_and_aft_tube_validates() -> None:
    VehicleGeometry.validate(_geometry_b())


def test_a_mid_transition_fore_diameter_mismatch_with_forward_tube_is_rejected() -> None:
    data = _geometry_b()
    data["mid_transition"] = {"length": 0.1, "fore_diameter": 0.09, "aft_diameter": 0.08}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_an_aft_tube_diameter_mismatch_with_mid_transition_is_rejected() -> None:
    data = _geometry_b()
    data["aft_tube"] = {"length": 0.2, "diameter": 0.09}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_a_tail_transition_fore_diameter_need_not_match_the_preceding_component() -> None:
    # fixture B's tail_transition.fore_diameter=0.06 < aft_tube.diameter=0.08 -- a legal
    # rearward step-down, not required to match exactly.
    geometry = VehicleGeometry.model_validate(_geometry_b())
    assert geometry.tail_transition.fore_diameter == pytest.approx(0.06)


def test_a_forward_facing_step_at_the_tail_transition_is_rejected() -> None:
    data = _geometry_b()
    data["tail_transition"] = {"length": 0.05, "fore_diameter": 0.2, "aft_diameter": 0.04}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


# -- rule 3: slot coherence ----------------------------------------------------------------------


def test_aft_tube_without_a_mid_transition_is_rejected() -> None:
    data = _geometry_b()
    del data["mid_transition"]
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_a_tail_transition_with_only_a_forward_tube_validates() -> None:
    data = _geometry_a()
    data["tail_transition"] = {"length": 0.05, "fore_diameter": 0.15, "aft_diameter": 0.1}
    VehicleGeometry.validate(data)


# -- rule 4: fin station must lie on a body component --------------------------------------------


def test_a_fin_station_within_the_body_stack_validates() -> None:
    VehicleGeometry.validate(_geometry_a())


def test_a_fin_station_past_total_length_is_rejected() -> None:
    data = _geometry_a()
    data["fins"] = {**data["fins"], "station": 5.0}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_a_fin_station_plus_root_chord_exceeding_total_length_is_rejected() -> None:
    data = _geometry_a()
    data["fins"] = {**data["fins"], "station": 1.19, "root_chord": 0.1}  # 1.29 > 1.2
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


# -- rule 5: tip_chord <= root_chord is NOT enforced; count >= 1 IS -----------------------------


def test_a_reverse_taper_fin_set_is_legal() -> None:
    data = _geometry_a()
    data["fins"] = {**data["fins"], "tip_chord": 0.3}  # tip > root
    VehicleGeometry.validate(data)


def test_a_fin_count_of_zero_is_rejected() -> None:
    with pytest.raises(ConfigError):
        FinSet.validate(
            {
                "count": 0,
                "root_chord": 0.1,
                "tip_chord": 0.05,
                "semispan": 0.08,
                "sweep_length": 0.04,
                "thickness": 0.004,
                "profile": "square",
                "station": 1.0,
            }
        )


# -- rule 6: launch_lug.inner_diameter < outer_diameter ------------------------------------------


def test_a_launch_lug_with_a_smaller_inner_diameter_validates() -> None:
    LaunchLug.validate(
        {"count": 1, "outer_diameter": 0.01, "inner_diameter": 0.006, "length": 0.03}
    )


def test_a_launch_lug_with_inner_diameter_greater_than_outer_is_rejected() -> None:
    with pytest.raises(ConfigError):
        LaunchLug.validate(
            {"count": 1, "outer_diameter": 0.01, "inner_diameter": 0.02, "length": 0.03}
        )


def test_a_launch_lug_with_inner_diameter_equal_to_outer_is_rejected() -> None:
    with pytest.raises(ConfigError):
        LaunchLug.validate(
            {"count": 1, "outer_diameter": 0.01, "inner_diameter": 0.01, "length": 0.03}
        )


def test_a_vehicle_geometry_may_include_a_launch_lug() -> None:
    data = _geometry_a()
    data["launch_lug"] = {"count": 2, "outer_diameter": 0.01, "length": 0.03}
    geometry = VehicleGeometry.model_validate(data)
    assert geometry.launch_lug is not None
    assert geometry.launch_lug.count == 2


# -- rule 7: per-shape shape_parameter ranges (RP-018 -- replaces RP-017's generic [0, 1]) -------
#
# conical/ellipsoid ignore the parameter entirely (shapes.py) and are pinned to exactly 0.0
# rather than left unconstrained (RP-018's documented choice -- a caller cannot pass a parameter
# that would silently do nothing while looking meaningful). ogive/power/parabolic/haack keep the
# [0, 1] range RP-017 used generically, now applied per-shape instead of to every shape alike.


def test_a_nose_shape_parameter_within_0_1_validates_for_ogive() -> None:
    data = _geometry_a()
    data["nose"] = {**data["nose"], "shape": "ogive", "shape_parameter": 0.5}
    VehicleGeometry.validate(data)


def test_a_nose_shape_parameter_above_1_is_rejected_for_ogive() -> None:
    data = _geometry_a()
    data["nose"] = {**data["nose"], "shape": "ogive", "shape_parameter": 1.5}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_a_transition_shape_parameter_below_0_is_rejected_for_the_default_conical_shape() -> None:
    data = _geometry_b()
    data["mid_transition"] = {**data["mid_transition"], "shape_parameter": -0.1}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


@pytest.mark.parametrize("shape", ["power", "parabolic", "haack"])
def test_a_nose_shape_parameter_within_0_1_validates_for_power_parabolic_haack(
    shape: str,
) -> None:
    data = _geometry_a()
    data["nose"] = {**data["nose"], "shape": shape, "shape_parameter": 0.5}
    VehicleGeometry.validate(data)


@pytest.mark.parametrize("shape", ["power", "parabolic", "haack"])
def test_a_nose_shape_parameter_above_1_is_rejected_for_power_parabolic_haack(shape: str) -> None:
    data = _geometry_a()
    data["nose"] = {**data["nose"], "shape": shape, "shape_parameter": 1.1}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_a_conical_nose_accepts_the_default_zero_shape_parameter() -> None:
    data = _geometry_a()
    data["nose"] = {**data["nose"], "shape": "conical"}  # shape_parameter defaults to 0.0
    VehicleGeometry.validate(data)


def test_a_conical_nose_rejects_a_nonzero_shape_parameter() -> None:
    data = _geometry_a()
    data["nose"] = {**data["nose"], "shape": "conical", "shape_parameter": 0.3}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_an_ellipsoid_nose_rejects_a_nonzero_shape_parameter() -> None:
    data = _geometry_a()
    data["nose"] = {**data["nose"], "shape": "ellipsoid", "shape_parameter": 0.3}
    with pytest.raises(ConfigError):
        VehicleGeometry.validate(data)


def test_a_transition_shape_parameter_range_follows_its_own_shape_not_the_generic_placeholder() -> (
    None
):
    data = _geometry_b()
    data["mid_transition"] = {
        **data["mid_transition"],
        "shape": "haack",
        "shape_parameter": 0.9,
    }
    VehicleGeometry.validate(data)


# -- component-model field constraints (quick smoke coverage, not exhaustive) --------------------


def test_nose_cone_rejects_a_non_positive_length() -> None:
    with pytest.raises(ConfigError):
        NoseCone.validate({"length": 0.0, "base_diameter": 0.1, "shape": "conical"})


def test_body_tube_rejects_a_non_positive_diameter() -> None:
    with pytest.raises(ConfigError):
        BodyTube.validate({"length": 0.5, "diameter": 0.0})


def test_transition_allows_a_zero_length() -> None:
    Transition.validate({"length": 0.0, "fore_diameter": 0.1, "aft_diameter": 0.08})


def test_vehicle_geometry_round_trips_through_a_plain_dict() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_b())
    round_tripped = VehicleGeometry.model_validate(geometry.model_dump())
    assert round_tripped == geometry


def test_max_diameter_component_names_the_field_that_sets_max_body_diameter() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.max_diameter_component in {"nose.base_diameter", "forward_tube.diameter"}


def test_surface_roughness_m_defaults_to_the_aircraft_mass_production_paint_value() -> None:
    geometry = VehicleGeometry.model_validate(_geometry_a())
    assert geometry.surface_roughness_m == pytest.approx(20e-6)
