"""`models/aerodynamics/openrocket/fins_drag.py` (RP-024, OpenRocket-aerodynamics stage, §7.5):
fin pressure drag -- leading edge (3.89)/(3.90), sweep correction (3.91), trailing edge (3.92),
total (3.93).

The rounded/airfoil leading-edge formula (3.89) is restated independently below (written out
again in this file, not obtained by calling `fins_drag.py`'s own private helper) -- the same
convention `test_openrocket_base.py`/`test_openrocket_transitions.py` use for their own
equations. `stagnation_cd`/`base_cd_component` themselves are the one deliberate exception: per
the ticket, those two sideways-reused L1 functions (each with its own dedicated test file
already) are called directly to build the expected value here, not re-derived.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import FinSet, VehicleGeometry
from rocket_physics.models.aerodynamics.openrocket.base import base_cd_component
from rocket_physics.models.aerodynamics.openrocket.fins_drag import fin_pressure_cd
from rocket_physics.models.aerodynamics.openrocket.stagnation import stagnation_cd

# -- independent oracle for (3.89), the rounded/airfoil leading-edge formula -------------------


def _rounded_leading_edge_cd_perp(mach: float) -> float:
    """(3.89), restated standalone -- not imported from fins_drag.py."""
    if mach < 0.9:
        return (1.0 - mach**2) ** (-0.417) - 1.0
    if mach < 1.0:
        return 1.0 - 1.785 * (mach - 0.9)
    return 1.214 - 0.502 / mach**2 + 0.1095 / mach**4


# -- fixtures ------------------------------------------------------------------------------------


def _fins(**overrides: object) -> FinSet:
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
    return FinSet.model_validate(data)


def _geometry(fins: FinSet, reference_diameter: float = 0.2) -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": reference_diameter, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": reference_diameter},
            "fins": fins,
        }
    )


# -- leading edge: rounded/airfoil Mach branches (3.89) ------------------------------------------


def _implied_leading_edge(result: np.ndarray, geometry: VehicleGeometry) -> np.ndarray:
    """Undo (3.93)'s S_ref rescale to recover the leading-edge term alone -- valid only when
    the trailing edge is exactly zero (profile="airfoil") and the sweep correction is a no-op
    (sweep_length=0.0, so cos**2(Gamma_L) == 1), which every caller below arranges."""
    return result * geometry.reference_area / geometry.fin_frontal_area


def test_rounded_leading_edge_low_branch_matches_a_hand_computed_value() -> None:
    fins = _fins(profile="airfoil", sweep_length=0.0)
    geometry = _geometry(fins)
    mach = np.array([0.5])

    result = fin_pressure_cd(fins, geometry, mach)

    expected = _rounded_leading_edge_cd_perp(0.5)
    assert _implied_leading_edge(result, geometry)[0] == pytest.approx(expected, rel=1e-12)


def test_rounded_leading_edge_mid_branch_matches_a_hand_computed_value() -> None:
    fins = _fins(profile="airfoil", sweep_length=0.0)
    geometry = _geometry(fins)
    mach = np.array([0.95])

    result = fin_pressure_cd(fins, geometry, mach)

    expected = _rounded_leading_edge_cd_perp(0.95)
    assert _implied_leading_edge(result, geometry)[0] == pytest.approx(expected, rel=1e-12)


def test_rounded_leading_edge_high_branch_matches_a_hand_computed_value() -> None:
    fins = _fins(profile="rounded", sweep_length=0.0)
    geometry = _geometry(fins)
    mach = np.array([1.5])

    result = fin_pressure_cd(fins, geometry, mach)

    expected_le = _rounded_leading_edge_cd_perp(1.5)
    expected_te = 0.5 * base_cd_component(np.array([1.5]))[0]
    expected_frontal = expected_le + expected_te
    expected = expected_frontal * geometry.fin_frontal_area / geometry.reference_area
    assert result[0] == pytest.approx(expected, rel=1e-12)


def test_rounded_leading_edge_branches_agree_exactly_at_mach_one() -> None:
    # Mid branch at Ma=1: 1 - 1.785*0.1 = 0.8215. High branch at Ma=1: 1.214 - 0.502 + 0.1095 =
    # 0.8215. Unlike the Ma=0.9 boundary below, (3.89)'s mid/high branches agree exactly here.
    fins = _fins(profile="airfoil", sweep_length=0.0)
    geometry = _geometry(fins)

    just_below = fin_pressure_cd(fins, geometry, np.array([1.0 - 1e-9]))[0]
    just_above = fin_pressure_cd(fins, geometry, np.array([1.0 + 1e-9]))[0]

    assert just_above == pytest.approx(just_below, rel=1e-6)


def test_rounded_leading_edge_branches_meet_with_a_small_documented_jump_at_mach_0_9() -> None:
    # Low branch at Ma=0.9: (1-0.81)**(-0.417) - 1 ~= 0.99939. Mid branch at Ma=0.9: 1 -
    # 1.785*0 = 1.0 exactly. A small, real discontinuity (~6e-4 in C_D terms) inherent to the
    # source formula -- the same "kink is real and expected" framing stagnation_cd's own Ma=1
    # kink test uses, not a gap the implementation papered over.
    fins = _fins(profile="airfoil", sweep_length=0.0)
    geometry = _geometry(fins)

    just_below = fin_pressure_cd(fins, geometry, np.array([0.9 - 1e-9]))[0]
    just_above = fin_pressure_cd(fins, geometry, np.array([0.9 + 1e-9]))[0]
    jump = _implied_leading_edge(np.array([just_above - just_below]), geometry)[0]

    assert abs(jump) < 1e-2  # small
    assert abs(jump) > 1e-6  # but real, not numerical noise


# -- leading edge: square profile (3.90) ----------------------------------------------------------


def test_square_leading_edge_equals_stagnation_cd_exactly() -> None:
    fins = _fins(profile="square", sweep_length=0.0)
    # Force the trailing edge away from confusing the comparison: square's own trailing edge is
    # base_cd_component(mach), not zero, so subtract it back out rather than relying on it being
    # zero (unlike the airfoil fixtures above).
    geometry = _geometry(fins)
    mach = np.array([0.3, 0.8, 1.0, 2.0])

    result = fin_pressure_cd(fins, geometry, mach)

    expected_le = stagnation_cd(mach)
    expected_te = base_cd_component(mach)
    expected = (expected_le + expected_te) * geometry.fin_frontal_area / geometry.reference_area
    assert result == pytest.approx(expected, rel=1e-12)
    # And a direct comparison confirming the LE half really is stagnation_cd, not a coincidence
    # of the combined total: back the TE term out and compare to stagnation_cd(mach) itself.
    implied_le = _implied_leading_edge(result, geometry) - expected_te
    assert implied_le == pytest.approx(stagnation_cd(mach), rel=1e-12)


# -- sweep correction (3.91): applies to every profile alike -------------------------------------


def test_sweep_correction_scales_leading_edge_by_cos_squared_of_the_sweep_angle() -> None:
    mach = np.array([0.5])
    unswept = _fins(profile="airfoil", sweep_length=0.0, semispan=0.08)
    swept = _fins(profile="airfoil", sweep_length=0.05, semispan=0.08)
    geometry_unswept = _geometry(unswept)
    geometry_swept = _geometry(swept)
    assert geometry_unswept.leading_edge_sweep_angle == pytest.approx(0.0, abs=1e-12)
    gamma_l = geometry_swept.leading_edge_sweep_angle
    assert gamma_l > 0.0  # a genuinely nonzero sweep angle, not a degenerate fixture

    result_unswept = fin_pressure_cd(unswept, geometry_unswept, mach)
    result_swept = fin_pressure_cd(swept, geometry_swept, mach)

    expected_ratio = math.cos(gamma_l) ** 2
    assert result_swept[0] == pytest.approx(result_unswept[0] * expected_ratio, rel=1e-9)
    # And NOT equal without the correction -- guards against a future change silently dropping
    # (3.91) (same "confirm it's not coincidentally equal" pattern transitions.py's own ogive
    # factor test uses).
    assert result_swept[0] != pytest.approx(result_unswept[0], rel=1e-6)


# -- trailing edge (3.92): all three profile cases -------------------------------------------------


def test_trailing_edge_square_profile_uses_the_full_base_cd() -> None:
    fins = _fins(profile="square", sweep_length=0.0)
    geometry = _geometry(fins)
    mach = np.array([0.5])

    result = fin_pressure_cd(fins, geometry, mach)

    implied_te = _implied_leading_edge(result, geometry)[0] - stagnation_cd(mach)[0]
    assert implied_te == pytest.approx(base_cd_component(mach)[0], rel=1e-12)


def test_trailing_edge_rounded_profile_uses_half_the_base_cd() -> None:
    fins = _fins(profile="rounded", sweep_length=0.0)
    geometry = _geometry(fins)
    mach = np.array([0.5])

    result = fin_pressure_cd(fins, geometry, mach)

    implied_te = _implied_leading_edge(result, geometry)[0] - _rounded_leading_edge_cd_perp(0.5)
    assert implied_te == pytest.approx(0.5 * base_cd_component(mach)[0], rel=1e-9)


def test_trailing_edge_airfoil_profile_is_exactly_zero() -> None:
    fins = _fins(profile="airfoil", sweep_length=0.0)
    geometry = _geometry(fins)
    mach = np.array([0.5])

    result = fin_pressure_cd(fins, geometry, mach)

    implied_te = _implied_leading_edge(result, geometry)[0] - _rounded_leading_edge_cd_perp(0.5)
    assert implied_te == pytest.approx(0.0, abs=1e-12)


# -- full profile mapping table: each profile a different value ----------------------------------


def test_profile_mapping_produces_a_different_value_for_each_profile() -> None:
    mach = np.array([0.5])
    square = _fins(profile="square", sweep_length=0.0)
    rounded = _fins(profile="rounded", sweep_length=0.0)
    airfoil = _fins(profile="airfoil", sweep_length=0.0)

    result_square = fin_pressure_cd(square, _geometry(square), mach)[0]
    result_rounded = fin_pressure_cd(rounded, _geometry(rounded), mach)[0]
    result_airfoil = fin_pressure_cd(airfoil, _geometry(airfoil), mach)[0]

    expected_square = (
        (stagnation_cd(mach)[0] + base_cd_component(mach)[0])
        * square.count
        * square.thickness
        * square.semispan
        / _geometry(square).reference_area
    )
    rescale = (
        rounded.count * rounded.thickness * rounded.semispan / _geometry(rounded).reference_area
    )
    expected_rounded = (
        _rounded_leading_edge_cd_perp(0.5) + 0.5 * base_cd_component(mach)[0]
    ) * rescale
    expected_airfoil = _rounded_leading_edge_cd_perp(0.5) * rescale

    assert result_square == pytest.approx(expected_square, rel=1e-12)
    assert result_rounded == pytest.approx(expected_rounded, rel=1e-12)
    assert result_airfoil == pytest.approx(expected_airfoil, rel=1e-12)
    # All three distinct -- confirms each profile really routes through its own leading+trailing
    # edge combination, not a dispatch bug that silently collapses two of them together.
    assert result_square != pytest.approx(result_rounded, rel=1e-6)
    assert result_square != pytest.approx(result_airfoil, rel=1e-6)
    assert result_rounded != pytest.approx(result_airfoil, rel=1e-6)


# -- the S_ref / fin_frontal_area rescale (3.93) --------------------------------------------------


def test_result_is_rescaled_to_the_fin_frontal_area_over_the_geometrys_reference_area() -> None:
    # Doubling reference_diameter quarters reference_area (pi/4*d**2) and therefore the output --
    # the same "already-at-S_ref" convention friction_cd/base_cd/transition_pressure_cd's own test
    # files check (test_openrocket_transitions.py's test_output_is_rescaled_to_the_geometrys_own_
    # reference_area).
    fins = _fins(profile="rounded", sweep_length=0.02)
    small_ref = _geometry(fins, reference_diameter=0.2)
    large_ref = _geometry(fins, reference_diameter=0.4)
    mach = np.array([0.5])

    small_result = fin_pressure_cd(fins, small_ref, mach)
    large_result = fin_pressure_cd(fins, large_ref, mach)

    assert large_result[0] == pytest.approx(small_result[0] / 4.0, rel=1e-9)


def test_result_scales_linearly_with_the_fin_frontal_area() -> None:
    # fin_frontal_area = count*thickness*semispan (RP-017) -- doubling thickness alone doubles
    # fin_frontal_area and therefore the output, holding everything else (including the LE/TE
    # Cd's, which do not depend on thickness) fixed.
    thin = _fins(profile="rounded", sweep_length=0.02, thickness=0.004)
    thick = _fins(profile="rounded", sweep_length=0.02, thickness=0.008)
    mach = np.array([0.5])

    thin_result = fin_pressure_cd(thin, _geometry(thin), mach)
    thick_result = fin_pressure_cd(thick, _geometry(thick), mach)

    assert thick_result[0] == pytest.approx(thin_result[0] * 2.0, rel=1e-9)


# -- fins vs geometry.fins: geometry supplies reference_area only -------------------------------


def test_fin_pressure_cd_uses_the_passed_fins_not_geometry_fins_for_sweep_and_frontal_area() -> (
    None
):
    # Regression guard (code-review finding, RP-024): fin_frontal_area (count*thickness*semispan)
    # and leading_edge_sweep_angle (atan(sweep_length/semispan)) are both pure functions of
    # FinSet alone -- geometry is consulted only for reference_area, exactly like
    # transition_pressure_cd's own "geometry only supplies S_ref, everything else comes from the
    # passed component" convention (transitions.py's `_shoulder_pressure_cd`/
    # `_boattail_pressure_cd` never read geometry.mid_transition/tail_transition). A geometry
    # built from a *different* FinSet than the one passed in must not leak into the sweep
    # correction or the frontal-area rescale.
    passed_fins = _fins(profile="airfoil", sweep_length=0.05, semispan=0.08, thickness=0.004)
    stale_geometry_fins = _fins(profile="airfoil", sweep_length=0.0, semispan=0.08, thickness=0.002)
    geometry = _geometry(stale_geometry_fins)
    mach = np.array([0.5])

    result = fin_pressure_cd(passed_fins, geometry, mach)

    gamma_l = math.atan(passed_fins.sweep_length / passed_fins.semispan)
    leading_edge = _rounded_leading_edge_cd_perp(0.5) * math.cos(gamma_l) ** 2
    frontal_area = passed_fins.count * passed_fins.thickness * passed_fins.semispan
    expected = leading_edge * frontal_area / geometry.reference_area
    assert result[0] == pytest.approx(expected, rel=1e-12)
    # And NOT the value geometry.fins (the stale one) would have produced.
    wrong_leading_edge = _rounded_leading_edge_cd_perp(0.5) * math.cos(0.0) ** 2
    wrong_frontal_area = (
        stale_geometry_fins.count * stale_geometry_fins.thickness * stale_geometry_fins.semispan
    )
    wrong_expected = wrong_leading_edge * wrong_frontal_area / geometry.reference_area
    assert result[0] != pytest.approx(wrong_expected, rel=1e-6)


# -- vectorization --------------------------------------------------------------------------------


def test_fin_pressure_cd_is_vectorized_over_a_mach_array() -> None:
    fins = _fins(profile="rounded", sweep_length=0.02)
    geometry = _geometry(fins)
    mach = np.linspace(0.0, 3.0, 9)

    result = fin_pressure_cd(fins, geometry, mach)

    assert result.shape == mach.shape
    assert np.all(np.isfinite(result))


def test_fin_pressure_cd_does_not_raise_a_runtime_warning_at_mach_zero() -> None:
    # Regression guard, same "np.where evaluates both branches eagerly" pattern
    # stagnation.py/base.py's own analogous tests use: Ma=0.0 must not divide-by-zero or raise
    # on the discarded high branch of (3.89).
    fins = _fins(profile="rounded", sweep_length=0.02)
    geometry = _geometry(fins)
    with np.errstate(all="raise"):
        result = fin_pressure_cd(fins, geometry, np.array([0.0, 0.5, 1.0, 2.0]))
    assert np.all(np.isfinite(result))
