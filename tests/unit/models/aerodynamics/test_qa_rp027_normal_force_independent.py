"""QA independent-verification tests for RP-027 (`normal_force.py`).

Deliberately does NOT reuse the developer's own test fixtures/oracle functions in
`test_openrocket_normal_force.py` -- every expected value here is derived from a *different*
closed form or a fresh numeric integration than the implementation uses, specifically targeting
the gaps an adversarial QA pass should close:

- the developer's own test file only ever constructs `shape="conical"` noses, so it never
  actually exercises `shapes.enclosed_volume`'s quadrature for a non-conical profile (it could
  pass even if `_nose_term` silently special-cased conical and used the old `(2/3)*length`
  constant for everything else). This file uses `shape="ellipsoid"`, whose nose-CP station has a
  *known textbook closed form* independent of scipy's quadrature: a half-prolate-ellipsoid of
  revolution has volume `V = (2/3)*pi*R**2*L` exactly (elementary calculus, not SciPy), giving
  `X_B = L - V/A(L) = L/3` -- provably NOT the cone's `(2/3)*L`.
- the frustum volume formula is cross-checked here by numerically integrating the linear radius
  profile `r(x) = r1 + (r2-r1)*x/L` with `scipy.integrate.quad` directly in this file, not by
  calling (or importing) `normal_force._frustum_volume`.
- the beta-direction claim and a second multi-component x_cp hand-calc use fresh numbers, not the
  developer's own fixture values.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from scipy.integrate import quad

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients


def _fins(**overrides: object) -> dict:
    data: dict = {
        "count": 3,
        "root_chord": 0.1,
        "tip_chord": 0.05,
        "semispan": 0.08,
        "sweep_length": 0.0,
        "thickness": 0.004,
        "profile": "square",
        "station": 0.3,
    }
    data.update(overrides)
    return data


def _find(components: tuple, name: str):
    for component in components:
        if component.name == name:
            return component
    raise AssertionError(f"no component named {name!r}")


# -- item 1: nose-slope fix, own construction (different numbers from the dev fixture) ----------


def test_nose_slope_equals_2_0_when_base_equals_reference_diameter() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.25, "base_diameter": 0.12, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.12},
            "fins": _fins(station=0.3),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    nose = _find(breakdown.components, "nose")
    assert nose.slope[0] == pytest.approx(2.0, rel=1e-12)


def test_nose_slope_is_not_hardwired_2_0_with_own_ratio() -> None:
    # base_diameter=0.05 against reference_diameter=0.09 (reached via a downstream shoulder) --
    # different numbers from the architecture doc's own 0.08/0.103 worked example.
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.15, "base_diameter": 0.05, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.05},
            "mid_transition": {"length": 0.05, "fore_diameter": 0.05, "aft_diameter": 0.09},
            "aft_tube": {"length": 0.1, "diameter": 0.09},
            "fins": _fins(station=0.3, root_chord=0.08),
        }
    )
    assert geometry.reference_diameter == pytest.approx(0.09)
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    nose = _find(breakdown.components, "nose")
    expected = 2.0 * (0.05 / 0.09) ** 2
    assert expected == pytest.approx(0.6172839506172839, rel=1e-12)
    assert nose.slope[0] == pytest.approx(expected, rel=1e-9)
    assert nose.slope[0] != pytest.approx(2.0, rel=1e-3)


# -- item 2: body tube contributes exactly 0.0 ---------------------------------------------------


def test_body_tube_c_na_is_exactly_zero_not_merely_small() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.4, "diameter": 0.1},
            "fins": _fins(station=0.4),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0, 0.3, 0.9]))
    tube = _find(breakdown.components, "forward_tube")
    assert tube.slope.tolist() == [0.0, 0.0, 0.0]


# -- item 3: transition sign, own geometry -------------------------------------------------------


def test_shoulder_and_boattail_signs_and_magnitudes_own_numbers() -> None:
    shoulder = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.1, "base_diameter": 0.07, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.07},
            "mid_transition": {"length": 0.08, "fore_diameter": 0.07, "aft_diameter": 0.14},
            "fins": _fins(station=0.2, root_chord=0.08),
        }
    )
    boattail = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.1, "base_diameter": 0.14, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.14},
            "mid_transition": {"length": 0.08, "fore_diameter": 0.14, "aft_diameter": 0.07},
            "fins": _fins(station=0.2, root_chord=0.08),
        }
    )
    d_ref = 0.14
    expected_shoulder = 2.0 * ((0.14 / d_ref) ** 2 - (0.07 / d_ref) ** 2)
    expected_boattail = 2.0 * ((0.07 / d_ref) ** 2 - (0.14 / d_ref) ** 2)
    assert expected_shoulder == pytest.approx(1.5, rel=1e-12)
    assert expected_boattail == pytest.approx(-1.5, rel=1e-12)

    t1 = _find(normal_force_coefficients(shoulder, np.array([0.0])).components, "mid_transition")
    t2 = _find(normal_force_coefficients(boattail, np.array([0.0])).components, "mid_transition")
    assert t1.slope[0] == pytest.approx(expected_shoulder, rel=1e-9)
    assert t2.slope[0] == pytest.approx(expected_boattail, rel=1e-9)
    assert t1.slope[0] > 0.0
    assert t2.slope[0] < 0.0
    assert t1.slope[0] == pytest.approx(-t2.slope[0], rel=1e-9)


# -- item 4: nose CP, non-conical shape, closed-form cross-check (NOT scipy, NOT the cone const) -


def test_ellipsoid_nose_cp_matches_textbook_half_ellipsoid_closed_form_not_cone_fraction() -> None:
    # Half-prolate-ellipsoid of revolution, semi-axes (L, R): V = (2/3)*pi*R**2*L exactly
    # (elementary calculus: integral_0^L pi*R**2*(1-(x/L)**2) dx = pi*R**2*(L - L/3)).
    # => X_B = L - V/A(L) = L - (2/3)*L = L/3 -- provably different from the cone's (2/3)*L.
    length, base_diameter = 0.3, 0.1
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": length, "base_diameter": base_diameter, "shape": "ellipsoid"},
            "forward_tube": {"length": 0.3, "diameter": base_diameter},
            "fins": _fins(station=0.3),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    nose = _find(breakdown.components, "nose")

    expected_station = length / 3.0
    cone_station = (2.0 / 3.0) * length
    assert nose.station[0] == pytest.approx(expected_station, rel=1e-6)
    assert nose.station[0] != pytest.approx(cone_station, rel=1e-3)
    # slope is unaffected by shape (3.19 only cares about A(0)/A(L)); base==ref here so 2.0.
    assert nose.slope[0] == pytest.approx(2.0, rel=1e-9)


def test_power_nose_n_half_cp_matches_independent_closed_form_integral() -> None:
    # power shape with parameter n: r(x) = R*(x/L)**n. Closed form:
    # V = pi*R**2 * integral_0^L (x/L)**(2n) dx = pi*R**2*L/(2n+1).
    # => X_B = L - V/A(L) = L*(1 - 1/(2n+1)) = L*2n/(2n+1). For n=0.5: X_B = L/2.
    length, base_diameter, n = 0.3, 0.1, 0.5
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {
                "length": length,
                "base_diameter": base_diameter,
                "shape": "power",
                "shape_parameter": n,
            },
            "forward_tube": {"length": 0.3, "diameter": base_diameter},
            "fins": _fins(station=0.3),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    nose = _find(breakdown.components, "nose")
    expected_station = length * (2 * n) / (2 * n + 1)
    assert expected_station == pytest.approx(0.15, rel=1e-12)  # L/2 at n=0.5
    assert nose.station[0] == pytest.approx(expected_station, rel=1e-6)
    cone_station = (2.0 / 3.0) * length
    assert nose.station[0] != pytest.approx(cone_station, rel=1e-3)


# -- item 5: frustum volume, independent numeric integration (no import of the module's helper) --


def test_frustum_volume_formula_matches_independent_numeric_integration_of_linear_radius() -> None:
    fore_d, aft_d, length = 0.06, 0.14, 0.2
    r1, r2 = fore_d / 2.0, aft_d / 2.0

    def integrand(x: float) -> float:
        r = r1 + (r2 - r1) * x / length
        return math.pi * r**2

    numeric_volume, _ = quad(integrand, 0.0, length)
    closed_form_volume = math.pi * length / 12.0 * (fore_d**2 + fore_d * aft_d + aft_d**2)
    assert closed_form_volume == pytest.approx(numeric_volume, rel=1e-9)

    # And the degenerate case (fore==aft) is exactly a cylinder, both ways.
    cyl_d = 0.1
    cyl_closed = math.pi * length / 12.0 * (cyl_d**2 + cyl_d * cyl_d + cyl_d**2)
    cyl_expected = (math.pi / 4.0 * cyl_d**2) * length
    assert cyl_closed == pytest.approx(cyl_expected, rel=1e-12)


def test_transition_station_matches_independent_numeric_volume_via_public_api() -> None:
    # Fully independent (3.28) cross-check for a transition's station: compute V numerically
    # (not via normal_force._frustum_volume, not via shapes.py), then X_B by hand, then compare
    # to what the public API returns.
    fore_d, aft_d, length = 0.06, 0.14, 0.2
    r1, r2 = fore_d / 2.0, aft_d / 2.0

    def integrand(x: float) -> float:
        r = r1 + (r2 - r1) * x / length
        return math.pi * r**2

    volume, _ = quad(integrand, 0.0, length)
    area_fore = math.pi / 4.0 * fore_d**2
    area_aft = math.pi / 4.0 * aft_d**2
    expected_station_local = (length * area_aft - volume) / (area_aft - area_fore)

    nose_len = 0.1
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": nose_len, "base_diameter": fore_d, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": fore_d},
            "mid_transition": {"length": length, "fore_diameter": fore_d, "aft_diameter": aft_d},
            "fins": _fins(station=0.3, root_chord=0.08),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    transition = _find(breakdown.components, "mid_transition")
    start = nose_len + 0.1
    assert transition.station[0] == pytest.approx(start + expected_station_local, rel=1e-6)


# -- item 6: fin CP, fresh numeric example -------------------------------------------------------


def test_fin_cp_fresh_numeric_example_matches_classical_barrowman_closed_form() -> None:
    root_chord, tip_chord, sweep = 0.2, 0.08, 0.1
    # Implementation's own formula (3.34), restated here independently:
    term1 = (sweep / 3.0) * (root_chord + 2 * tip_chord) / (root_chord + tip_chord)
    term2 = (
        (1.0 / 6.0)
        * (root_chord**2 + tip_chord**2 + root_chord * tip_chord)
        / (root_chord + tip_chord)
    )
    our_3_34 = term1 + term2
    # Classical Barrowman closed form (different algebraic shape, same quantity):
    classical = sweep * (root_chord + 2 * tip_chord) / (3 * (root_chord + tip_chord)) + (
        1.0 / 6.0
    ) * (root_chord + tip_chord - root_chord * tip_chord / (root_chord + tip_chord))
    assert our_3_34 == pytest.approx(classical, rel=1e-12)
    assert our_3_34 == pytest.approx(0.07999999999999999, rel=1e-9)

    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(
                station=0.3,
                root_chord=root_chord,
                tip_chord=tip_chord,
                semispan=0.1,
                sweep_length=sweep,
            ),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    fins = _find(breakdown.components, "fins")
    assert fins.station[0] == pytest.approx(0.3 + our_3_34, rel=1e-9)


# -- item 7: beta extension direction, fresh geometry with nonzero sweep ------------------------


def test_beta_extension_increases_fin_slope_with_mach_direction_matches_formula() -> None:
    # Analytic direction check on (3.40) itself, independent of any fixture:
    # (C_Na)_1 = K / (1 + sqrt(1 + (beta*c)**2)) with K, c > 0 constants (c = s**2/(A_fin*cosG)).
    # As Ma increases from 0, beta = sqrt(1-Ma**2) strictly decreases from 1 -> the bracketed
    # radical term strictly decreases -> the denominator strictly decreases -> the slope strictly
    # INCREASES. Confirmed both analytically and numerically below, with a fin geometry that has
    # nonzero sweep (the dev's own fixture used sweep_length=0.0 throughout).
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.12, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.12},
            "fins": _fins(
                count=4,
                root_chord=0.15,
                tip_chord=0.06,
                semispan=0.18,
                sweep_length=0.07,
                station=0.3,
            ),
        }
    )
    machs = np.array([0.0, 0.3, 0.6, 0.85, 0.999])
    breakdown = normal_force_coefficients(geometry, machs)
    fins = _find(breakdown.components, "fins")

    # Strictly monotonically increasing in Mach.
    diffs = np.diff(fins.slope)
    assert np.all(diffs > 0.0), f"fin slope not monotonically increasing in Ma: {fins.slope!r}"

    # And genuinely different (not a silent beta=1 no-op): relative change from Ma=0 to Ma=0.999
    # must be substantial (beta at 0.999 is ~0.0447, nowhere near beta=1).
    relative_change = (fins.slope[-1] - fins.slope[0]) / fins.slope[0]
    assert relative_change > 0.05, f"beta effect too small to be real: {relative_change!r}"


def test_beta_zero_mach_matches_independent_incompressible_formula_fresh_numbers() -> None:
    semispan, root_chord, tip_chord, sweep = 0.18, 0.15, 0.06, 0.07
    fin_area = (root_chord + tip_chord) / 2.0 * semispan
    midchord_offset = sweep + (tip_chord - root_chord) / 2.0
    gamma_c = math.atan(midchord_offset / semispan)
    reference_diameter = 0.12
    reference_area = math.pi / 4.0 * reference_diameter**2

    beta = 1.0  # Ma = 0
    radical = beta * semispan**2 / (fin_area * math.cos(gamma_c))
    numerator = 2.0 * math.pi * semispan**2 / reference_area
    single = numerator / (1.0 + math.sqrt(1.0 + radical**2))

    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": reference_diameter, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": reference_diameter},
            "fins": _fins(
                count=4,
                root_chord=root_chord,
                tip_chord=tip_chord,
                semispan=semispan,
                sweep_length=sweep,
                station=0.3,
            ),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    fins = _find(breakdown.components, "fins")

    r_t = geometry.fin_root_radius
    k_tb = 1.0 + r_t / (semispan + r_t)
    collapsed = single * (4 / 2.0) * 1.0 * k_tb  # N=4 -> interference 1.000
    assert fins.slope[0] == pytest.approx(collapsed, rel=1e-6)


# -- item 8: Ma>=1 boundary, exact ----------------------------------------------------------------


def test_ma_exactly_one_is_accepted_and_finite() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(station=0.3),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([1.0]))
    fins = _find(breakdown.components, "fins")
    assert math.isfinite(fins.slope[0])


def test_ma_just_below_one_does_not_raise() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(station=0.3),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.999]))
    fins = _find(breakdown.components, "fins")
    assert math.isfinite(fins.slope[0])


def test_ma_strictly_above_the_build_up_limit_raises_model_error_even_by_a_tiny_amount() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(station=0.3),
        }
    )
    with pytest.raises(ModelError):
        normal_force_coefficients(geometry, np.array([3.0 + 1e-9]))


# -- item 9: multi-fin interference buckets, all six requested counts ---------------------------


@pytest.mark.parametrize(
    ("fin_count", "expected_factor"),
    [(4, 1.000), (5, 0.948), (6, 0.913), (7, 0.854), (8, 0.810), (9, 0.750)],
)
def test_multi_fin_interference_bucket_own_check(fin_count: int, expected_factor: float) -> None:
    semispan, root_chord, tip_chord = 0.15, 0.1, 0.1
    reference_diameter = 0.1
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": reference_diameter, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": reference_diameter},
            "fins": _fins(
                count=fin_count,
                root_chord=root_chord,
                tip_chord=tip_chord,
                semispan=semispan,
                sweep_length=0.0,
                station=0.3,
            ),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))
    fins = _find(breakdown.components, "fins")

    fin_area = (root_chord + tip_chord) / 2.0 * semispan
    reference_area = math.pi / 4.0 * reference_diameter**2
    radical = 1.0 * semispan**2 / (fin_area * math.cos(0.0))
    numerator = 2.0 * math.pi * semispan**2 / reference_area
    single = numerator / (1.0 + math.sqrt(1.0 + radical**2))
    r_t = geometry.fin_root_radius
    k_tb = 1.0 + r_t / (semispan + r_t)
    expected = single * (fin_count / 2.0) * expected_factor * k_tb
    assert fins.slope[0] == pytest.approx(expected, rel=1e-6)


# -- item 10: K_T(B) fin-body interference, own hand-computed value ------------------------------


def test_k_tb_hand_computed_own_numbers() -> None:
    reference_diameter = 0.16
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": reference_diameter, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": reference_diameter},
            "fins": _fins(count=3, root_chord=0.1, tip_chord=0.1, semispan=0.24, station=0.3),
        }
    )
    r_t = geometry.fin_root_radius  # body radius at fin station == reference_diameter/2 here
    assert r_t == pytest.approx(0.08, rel=1e-9)
    expected_k_tb = 1.0 + 0.08 / (0.24 + 0.08)
    assert expected_k_tb == pytest.approx(1.25, rel=1e-12)

    breakdown_with = normal_force_coefficients(geometry, np.array([0.0]))
    fins_with = _find(breakdown_with.components, "fins")

    # Isolate K_T(B) by comparing against a hand-recomputed slope with k_tb forced to 1.0.
    fin_area = (0.1 + 0.1) / 2.0 * 0.24
    reference_area = math.pi / 4.0 * reference_diameter**2
    radical = 1.0 * 0.24**2 / (fin_area * math.cos(0.0))
    numerator = 2.0 * math.pi * 0.24**2 / reference_area
    single = numerator / (1.0 + math.sqrt(1.0 + radical**2))
    slope_without_k_tb = single * (3 / 2.0) * 1.0
    assert fins_with.slope[0] / slope_without_k_tb == pytest.approx(expected_k_tb, rel=1e-6)


def test_normal_force_module_does_not_import_barrowman() -> None:
    import ast
    import pathlib

    module_path = pathlib.Path("src/rocket_physics/models/aerodynamics/openrocket/normal_force.py")
    tree = ast.parse(module_path.read_text(encoding="utf-8"))
    imported_names: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported_names += [alias.name for alias in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported_names.append(node.module)
    assert not any("barrowman" in name for name in imported_names), imported_names


# -- item 11: component sum (3.29), fresh multi-component geometry -------------------------------


def test_x_cp_weighted_mean_fresh_multi_component_geometry() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.15, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 0.2, "diameter": 0.08},
            "mid_transition": {"length": 0.1, "fore_diameter": 0.08, "aft_diameter": 0.13},
            "fins": _fins(
                count=4,
                root_chord=0.09,
                tip_chord=0.04,
                semispan=0.12,
                sweep_length=0.03,
                station=0.3,
            ),
        }
    )
    assert geometry.reference_diameter == pytest.approx(0.13)

    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    d_ref = 0.13
    nose_slope = 2.0 * (0.08 / d_ref) ** 2
    nose_volume = math.pi * (0.08 / 2.0) ** 2 * 0.15 / 3.0  # conical closed form
    nose_area = math.pi / 4.0 * 0.08**2
    nose_station = 0.15 - nose_volume / nose_area

    trans_slope = 2.0 * ((0.13 / d_ref) ** 2 - (0.08 / d_ref) ** 2)
    fore_d, aft_d, length = 0.08, 0.13, 0.1

    def integrand(x: float) -> float:
        r = fore_d / 2.0 + (aft_d / 2.0 - fore_d / 2.0) * x / length
        return math.pi * r**2

    trans_volume, _ = quad(integrand, 0.0, length)
    area_fore = math.pi / 4.0 * fore_d**2
    area_aft = math.pi / 4.0 * aft_d**2
    trans_station_local = (length * area_aft - trans_volume) / (area_aft - area_fore)
    trans_start = 0.15 + 0.2
    trans_station = trans_start + trans_station_local

    fin_area = (0.09 + 0.04) / 2.0 * 0.12
    reference_area = math.pi / 4.0 * d_ref**2
    gamma_c = math.atan((0.03 + (0.04 - 0.09) / 2.0) / 0.12)
    radical = 1.0 * 0.12**2 / (fin_area * math.cos(gamma_c))
    numerator = 2.0 * math.pi * 0.12**2 / reference_area
    single = numerator / (1.0 + math.sqrt(1.0 + radical**2))
    r_t = geometry.fin_root_radius
    k_tb = 1.0 + r_t / (0.12 + r_t)
    fin_slope = single * (4 / 2.0) * 1.0 * k_tb

    fin_offset_term1 = (0.03 / 3.0) * (0.09 + 2 * 0.04) / (0.09 + 0.04)
    fin_offset_term2 = (1.0 / 6.0) * (0.09**2 + 0.04**2 + 0.09 * 0.04) / (0.09 + 0.04)
    fin_station = 0.3 + fin_offset_term1 + fin_offset_term2

    expected_total = nose_slope + trans_slope + fin_slope
    expected_weighted = (
        nose_slope * nose_station + trans_slope * trans_station + fin_slope * fin_station
    )
    expected_x_cp = expected_weighted / expected_total

    assert breakdown.c_z_alpha[0] == pytest.approx(expected_total, rel=1e-6)
    assert breakdown.x_cp[0] == pytest.approx(expected_x_cp, rel=1e-6)
