"""`models/aerodynamics/openrocket/normal_force.py` (RP-027, OpenRocket-aerodynamics stage, §8):
normal-force slope / centre-of-pressure build-up -- the lift half of this stage.

Every hand-computed expected value below is an independent, standalone evaluation of the
governing equations (written out again in this file, not obtained by calling `normal_force.py`)
-- the same convention `test_openrocket_base.py`/`test_openrocket_transitions.py` use for their
own equations. A few values are literal worked examples straight out of
`openrocket-aero-proposal.md`/`architecture-openrocket-aero.md` themselves (e.g. the MATLAB-V3
`1.207`-ish nose slope) -- these are cited as such, not re-derived from the implementation.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import FinSet, VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.normal_force import normal_force_coefficients

# -- independent oracles for (3.28)/(3.34)/(3.40), restated standalone ---------------------------


def _area(diameter: float) -> float:
    return math.pi / 4.0 * diameter**2


def _frustum_volume(fore_d: float, aft_d: float, length: float) -> float:
    return math.pi * length / 12.0 * (fore_d**2 + fore_d * aft_d + aft_d**2)


def _cone_volume(base_diameter: float, length: float) -> float:
    r = base_diameter / 2.0
    return math.pi * r**2 * length / 3.0


def _nose_station(length: float, base_diameter: float) -> float:
    volume = _cone_volume(base_diameter, length)
    return length - volume / _area(base_diameter)


def _transition_station_local(fore_d: float, aft_d: float, length: float) -> float:
    volume = _frustum_volume(fore_d, aft_d, length)
    return (length * _area(aft_d) - volume) / (_area(aft_d) - _area(fore_d))


def _fin_cp_offset(root_chord: float, tip_chord: float, x_t: float) -> float:
    term1 = (x_t / 3.0) * (root_chord + 2.0 * tip_chord) / (root_chord + tip_chord)
    term2 = (
        (1.0 / 6.0)
        * (root_chord**2 + tip_chord**2 + root_chord * tip_chord)
        / (root_chord + tip_chord)
    )
    return term1 + term2


def _barrowman_classical_fin_cp(root_chord: float, tip_chord: float, sweep_length: float) -> float:
    """Classical Barrowman closed-form fin-CP offset, restated from first principles
    (independent of `_fin_cp_offset`/(3.34) above): `X_r*(Cr+2Ct)/(3*(Cr+Ct)) + (1/6)*[Cr+Ct -
    Cr*Ct/(Cr+Ct)]`, `X_r` the root-to-tip leading-edge sweep distance."""
    term1 = sweep_length * (root_chord + 2.0 * tip_chord) / (3.0 * (root_chord + tip_chord))
    term2 = (1.0 / 6.0) * (
        root_chord + tip_chord - root_chord * tip_chord / (root_chord + tip_chord)
    )
    return term1 + term2


def _single_fin_slope(
    semispan: float, fin_area: float, gamma_c: float, reference_area: float, beta: float
) -> float:
    radical = beta * semispan**2 / (fin_area * math.cos(gamma_c))
    numerator = 2.0 * math.pi * semispan**2 / reference_area
    return numerator / (1.0 + math.sqrt(1.0 + radical**2))


def _interference(fin_count: int) -> float:
    table = {5: 0.948, 6: 0.913, 7: 0.854, 8: 0.810}
    if fin_count <= 4:
        return 1.000
    if fin_count > 8:
        return 0.750
    return table[fin_count]


def _k_tb(root_radius: float, semispan: float) -> float:
    return 1.0 + root_radius / (semispan + root_radius)


# -- fixtures --------------------------------------------------------------------------------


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


def _find(components: tuple, name: str):
    for component in components:
        if component.name == name:
            return component
    raise AssertionError(f"no component named {name!r} in {[c.name for c in components]!r}")


# -- nose slope (3.19): trap 1, the base-diameter-vs-reference-diameter slope ----------------


def test_nose_slope_is_classical_2_0_when_base_diameter_equals_reference_diameter() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(station=0.3),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    nose = _find(breakdown.components, "nose")
    assert nose.slope[0] == pytest.approx(2.0, rel=1e-9)
    assert nose.station[0] == pytest.approx(_nose_station(0.2, 0.1), rel=1e-9)
    assert nose.station[0] == pytest.approx((2.0 / 3.0) * 0.2, rel=1e-9)


def test_nose_slope_is_below_2_0_when_base_diameter_is_narrower_than_reference_diameter() -> None:
    # The MATLAB-V3-style case the ticket cites literally: nose.base_diameter=0.08 against
    # reference_diameter=0.103 (reached here via a flare after the forward tube) gives
    # 2*(0.08/0.103)**2 ~= 1.207, not the classical 2.0 -- openrocket-aero-proposal.md/
    # architecture-openrocket-aero.md's own worked example.
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.08},
            "mid_transition": {"length": 0.05, "fore_diameter": 0.08, "aft_diameter": 0.103},
            "aft_tube": {"length": 0.1, "diameter": 0.103},
            "fins": _fins(station=0.3, root_chord=0.1),
        }
    )
    assert geometry.reference_diameter == pytest.approx(0.103)

    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    nose = _find(breakdown.components, "nose")
    expected_slope = 2.0 * (0.08 / 0.103) ** 2  # the proposal doc's own literal worked example
    assert expected_slope == pytest.approx(1.206522763691206, rel=1e-9)
    assert nose.slope[0] == pytest.approx(expected_slope, rel=1e-9)
    assert nose.slope[0] != pytest.approx(2.0, rel=1e-3)  # not the hard-wired barrowman.py value
    assert nose.station[0] == pytest.approx(_nose_station(0.2, 0.08), rel=1e-9)


# -- body tube (3.19): contributes exactly 0 ---------------------------------------------------


def test_body_tube_slope_is_exactly_zero() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(station=0.3),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0, 0.5]))

    tube = _find(breakdown.components, "forward_tube")
    assert tube.slope[0] == 0.0
    assert tube.slope[1] == 0.0


# -- transitions (3.19) signed, (3.28) exact CP --------------------------------------------------


def test_shoulder_transition_has_positive_slope_and_a_hand_computed_station() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.08},
            "mid_transition": {"length": 0.1, "fore_diameter": 0.08, "aft_diameter": 0.12},
            "fins": _fins(station=0.2, root_chord=0.1),
        }
    )
    assert geometry.reference_diameter == pytest.approx(0.12)

    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    transition = _find(breakdown.components, "mid_transition")
    expected_slope = 2.0 * ((0.12 / 0.12) ** 2 - (0.08 / 0.12) ** 2)
    assert expected_slope == pytest.approx(10.0 / 9.0, rel=1e-9)
    assert transition.slope[0] == pytest.approx(expected_slope, rel=1e-9)
    assert transition.slope[0] > 0.0

    start = 0.2 + 0.1  # nose + forward_tube
    expected_station = start + _transition_station_local(0.08, 0.12, 0.1)
    assert transition.station[0] == pytest.approx(expected_station, rel=1e-6)


def test_boattail_transition_has_negative_slope_and_a_hand_computed_station() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.12, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.12},
            "mid_transition": {"length": 0.1, "fore_diameter": 0.12, "aft_diameter": 0.08},
            "fins": _fins(station=0.2, root_chord=0.1),
        }
    )
    assert geometry.reference_diameter == pytest.approx(0.12)

    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    transition = _find(breakdown.components, "mid_transition")
    expected_slope = 2.0 * ((0.08 / 0.12) ** 2 - (0.12 / 0.12) ** 2)
    assert expected_slope == pytest.approx(-10.0 / 9.0, rel=1e-9)
    assert transition.slope[0] == pytest.approx(expected_slope, rel=1e-9)
    assert transition.slope[0] < 0.0

    start = 0.2 + 0.1
    expected_station = start + _transition_station_local(0.12, 0.08, 0.1)
    assert transition.station[0] == pytest.approx(expected_station, rel=1e-6)


# -- volume integral: degenerate transition reduces to a cylinder's volume ----------------------


def test_transition_with_equal_diameters_has_zero_slope() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.1},
            "mid_transition": {"length": 0.2, "fore_diameter": 0.1, "aft_diameter": 0.1},
            "fins": _fins(station=0.2, root_chord=0.1),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    transition = _find(breakdown.components, "mid_transition")
    assert transition.slope[0] == 0.0


def test_transition_station_converges_to_the_midpoint_as_diameters_converge() -> None:
    # Independent cross-check of the frustum-volume formula's degenerate limit: as
    # fore_diameter -> aft_diameter, (3.28)'s X_B -> length/2 -- the exact value this module's
    # zero-slope fallback uses (not an arbitrary filler). A near-degenerate (not exactly equal)
    # pair exercises the *general* formula, not the fallback branch.
    near_degenerate_station = _transition_station_local(0.0999, 0.1001, 0.2)
    assert near_degenerate_station == pytest.approx(0.1, abs=1e-3)
    # And the frustum formula itself reduces exactly to the cylinder volume at fore==aft.
    assert _frustum_volume(0.1, 0.1, 0.2) == pytest.approx(_area(0.1) * 0.2, rel=1e-9)


# -- fin CP (3.34) ------------------------------------------------------------------------------


def test_fin_cp_matches_a_hand_computed_value() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(
                station=0.3, root_chord=0.12, tip_chord=0.06, semispan=0.08, sweep_length=0.04
            ),
        }
    )
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    fins = _find(breakdown.components, "fins")
    expected_offset = _fin_cp_offset(0.12, 0.06, 0.04)
    assert expected_offset == pytest.approx(0.04111111111111111, rel=1e-9)
    assert fins.station[0] == pytest.approx(0.3 + expected_offset, rel=1e-9)


def test_fin_cp_reduces_to_the_classical_barrowman_closed_form() -> None:
    # openrocket-aero-proposal.md §3.2: "for a trapezoidal fin it reproduces Barrowman exactly."
    root_chord, tip_chord, sweep_length = 0.15, 0.05, 0.03
    implemented = _fin_cp_offset(root_chord, tip_chord, sweep_length)
    classical = _barrowman_classical_fin_cp(root_chord, tip_chord, sweep_length)
    assert implemented == pytest.approx(classical, rel=1e-12)


# -- fin slope with beta (3.40): the headline extension ------------------------------------------


def _beta_fin_geometry(count: int = 3) -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.1},
            "fins": _fins(
                count=count,
                root_chord=0.1,
                tip_chord=0.1,
                semispan=0.2,
                sweep_length=0.0,
                station=0.3,
            ),
        }
    )


def test_fin_slope_at_ma_zero_matches_the_incompressible_barrowman_value() -> None:
    geometry = _beta_fin_geometry(count=3)
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    fins = _find(breakdown.components, "fins")
    single = _single_fin_slope(0.2, 0.02, 0.0, _area(0.1), beta=1.0)
    expected = single * 1.5 * _interference(3) * _k_tb(0.05, 0.2)
    assert expected == pytest.approx(17.799378875996968, rel=1e-6)
    assert fins.slope[0] == pytest.approx(expected, rel=1e-6)


def test_fin_slope_at_nontrivial_mach_differs_from_the_incompressible_value() -> None:
    geometry = _beta_fin_geometry(count=3)
    breakdown = normal_force_coefficients(geometry, np.array([0.0, 0.6]))

    fins = _find(breakdown.components, "fins")
    beta_06 = math.sqrt(1.0 - 0.6**2)
    single_06 = _single_fin_slope(0.2, 0.02, 0.0, _area(0.1), beta=beta_06)
    expected_06 = single_06 * 1.5 * _interference(3) * _k_tb(0.05, 0.2)
    assert expected_06 == pytest.approx(19.952915094254713, rel=1e-6)
    assert fins.slope[1] == pytest.approx(expected_06, rel=1e-6)
    # And genuinely different from Ma=0 -- confirms beta's effect is real, not a no-op.
    assert fins.slope[1] != pytest.approx(fins.slope[0], rel=1e-3)


def test_fin_slope_at_mach_one_is_finite_and_uses_beta_zero() -> None:
    # This module's own judgment call: Ma==1.0 is accepted (beta=0.0 exactly), not rejected --
    # see normal_force.py's module docstring, "The Ma>=1 judgment call".
    geometry = _beta_fin_geometry(count=3)
    breakdown = normal_force_coefficients(geometry, np.array([1.0]))

    fins = _find(breakdown.components, "fins")
    assert math.isfinite(fins.slope[0])
    # Mach 1 sits inside OpenRocket's 0.9-1.5 quartic now (architecture-alpha-drag.md 5.3); it
    # was 28.8 (beta = 0, (3.40) up to Mach 1) before AD-2.
    assert fins.slope[0] == pytest.approx(27.184631098871446, rel=1e-9)


def test_fin_slope_raises_model_error_above_mach_three() -> None:
    geometry = _beta_fin_geometry(count=3)
    with pytest.raises(ModelError):
        normal_force_coefficients(geometry, np.array([0.5, 3.01]))


@pytest.mark.parametrize("bad_mach", [float("nan"), float("inf"), -0.1])
def test_a_nan_infinite_or_negative_mach_is_a_model_error(bad_mach: float) -> None:
    geometry = _beta_fin_geometry(count=3)
    with pytest.raises(ModelError, match="Mach"):
        normal_force_coefficients(geometry, np.array([0.5, bad_mach]))


def test_fin_slope_is_supersonic_k1_from_mach_one_and_a_half() -> None:
    # (3.41) at alpha -> 0: single fin = (A_fin / A_ref) * 2 / sqrt(Ma^2 - 1),
    # then the same N/2, (3.54) and K_T factors.
    geometry = _beta_fin_geometry(count=3)
    mach = 2.0
    fins = _find(normal_force_coefficients(geometry, np.array([mach])).components, "fins")
    single = (0.02 / _area(0.1)) * 2.0 / math.sqrt(mach**2 - 1.0)
    expected = single * 1.5 * _interference(3) * _k_tb(0.05, 0.2)
    assert fins.slope[0] == pytest.approx(expected, rel=1e-9)


def test_fin_slope_is_continuous_across_the_transonic_bridge() -> None:
    # the quartic of architecture-alpha-drag.md 5.3 replaces the old straight line 1 -> 1.5, and
    # starts at Mach 0.9 where (3.40) ends
    geometry = _beta_fin_geometry(count=3)
    slope = _find(
        normal_force_coefficients(geometry, np.array([1.0, 1.25, 1.5, 3.0])).components, "fins"
    ).slope
    assert np.all(np.isfinite(slope)) and slope[3] > 0.0
    assert slope[1] != pytest.approx((slope[0] + slope[2]) / 2.0, rel=1e-3)  # not a straight line
    for edge in (0.9, 1.5):
        just = normal_force_coefficients(geometry, np.array([edge - 1e-9, edge + 1e-9]))
        below, above = _find(just.components, "fins").slope
        assert below == pytest.approx(above, rel=1e-6)


# -- multi-fin interference (3.53)/(3.54): every table bucket -----------------------------------


@pytest.mark.parametrize(
    "fin_count",
    [3, 4, 5, 6, 7, 8, 9],
)
def test_multi_fin_interference_table_matches_each_bucket(fin_count: int) -> None:
    geometry = _beta_fin_geometry(count=fin_count)
    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    fins = _find(breakdown.components, "fins")
    single = _single_fin_slope(0.2, 0.02, 0.0, _area(0.1), beta=1.0)
    expected = single * (fin_count / 2.0) * _interference(fin_count) * _k_tb(0.05, 0.2)
    assert fins.slope[0] == pytest.approx(expected, rel=1e-6)


def test_multi_fin_interference_factor_differs_above_four_fins() -> None:
    # Regression guard: N=4 and N=5 must not collapse to the same interference factor.
    geometry_4 = _beta_fin_geometry(count=4)
    geometry_5 = _beta_fin_geometry(count=5)
    slope_4 = _find(
        normal_force_coefficients(geometry_4, np.array([0.0])).components, "fins"
    ).slope[0]
    slope_5 = _find(
        normal_force_coefficients(geometry_5, np.array([0.0])).components, "fins"
    ).slope[0]
    # slope_5 / slope_4 should equal (5/2 * 0.948) / (4/2 * 1.0), not 5/4.
    expected_ratio = (5 / 2.0 * 0.948) / (4 / 2.0 * 1.0)
    assert slope_5 / slope_4 == pytest.approx(expected_ratio, rel=1e-6)
    assert slope_5 / slope_4 != pytest.approx(5.0 / 4.0, rel=1e-3)


# -- fin-body interference (3.56) ----------------------------------------------------------------


def test_fin_body_interference_hand_computed_value() -> None:
    # Two geometries with the same d_ref/fin geometry but different fin_root_radius (achieved by
    # placing the fins on a narrower aft section, not by changing reference_diameter) isolate
    # K_T(B) from every other factor in (3.40)/(3.53)/(3.54).
    geometry_wide_root = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.2, "shape": "conical"},
            "forward_tube": {"length": 0.3, "diameter": 0.2},
            "fins": _fins(
                count=3, root_chord=0.1, tip_chord=0.1, semispan=0.2, sweep_length=0.0, station=0.3
            ),
        }
    )
    geometry_narrow_root = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.2, "shape": "conical"},
            "forward_tube": {"length": 0.2, "diameter": 0.2},
            "mid_transition": {"length": 0.1, "fore_diameter": 0.2, "aft_diameter": 0.1},
            "aft_tube": {"length": 0.2, "diameter": 0.1},
            "fins": _fins(
                count=3, root_chord=0.1, tip_chord=0.1, semispan=0.2, sweep_length=0.0, station=0.6
            ),
        }
    )
    assert geometry_wide_root.reference_diameter == pytest.approx(0.2)
    assert geometry_narrow_root.reference_diameter == pytest.approx(0.2)
    assert geometry_wide_root.fin_root_radius == pytest.approx(0.1)
    assert geometry_narrow_root.fin_root_radius == pytest.approx(0.05)

    slope_wide = _find(
        normal_force_coefficients(geometry_wide_root, np.array([0.0])).components, "fins"
    ).slope[0]
    slope_narrow = _find(
        normal_force_coefficients(geometry_narrow_root, np.array([0.0])).components, "fins"
    ).slope[0]

    k_tb_wide = _k_tb(0.1, 0.2)
    k_tb_narrow = _k_tb(0.05, 0.2)
    assert k_tb_wide == pytest.approx(4.0 / 3.0, rel=1e-9)
    assert k_tb_narrow == pytest.approx(1.2, rel=1e-9)
    assert slope_wide / slope_narrow == pytest.approx(k_tb_wide / k_tb_narrow, rel=1e-6)
    assert slope_wide / slope_narrow == pytest.approx(1.1111111111111112, rel=1e-6)


# -- component sum (3.29): multi-component hand-computed x_cp ------------------------------------


def test_x_cp_is_the_slope_weighted_mean_station_across_components() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.1, "base_diameter": 0.1, "shape": "conical"},
            "forward_tube": {"length": 0.1, "diameter": 0.1},
            "mid_transition": {"length": 0.05, "fore_diameter": 0.1, "aft_diameter": 0.15},
            "aft_tube": {"length": 0.1, "diameter": 0.15},
            "fins": _fins(
                count=4,
                root_chord=0.05,
                tip_chord=0.05,
                semispan=0.1,
                sweep_length=0.0,
                station=0.3,
            ),
        }
    )
    assert geometry.reference_diameter == pytest.approx(0.15)

    breakdown = normal_force_coefficients(geometry, np.array([0.0]))

    nose_slope = 2.0 * (0.1 / 0.15) ** 2
    nose_station = _nose_station(0.1, 0.1)
    trans_slope = 2.0 * ((0.15 / 0.15) ** 2 - (0.1 / 0.15) ** 2)
    trans_station = 0.1 + 0.1 + _transition_station_local(0.1, 0.15, 0.05)
    fin_single = _single_fin_slope(0.1, 0.005, 0.0, _area(0.15), beta=1.0)
    fin_slope = fin_single * (4 / 2.0) * _interference(4) * _k_tb(0.075, 0.1)
    fin_offset = _fin_cp_offset(0.05, 0.05, 0.0)
    fin_station = 0.3 + fin_offset

    expected_total_slope = nose_slope + trans_slope + fin_slope
    expected_weighted = (
        nose_slope * nose_station + trans_slope * trans_station + fin_slope * fin_station
    )
    expected_x_cp = expected_weighted / expected_total_slope

    assert expected_total_slope == pytest.approx(5.139220260316926, rel=1e-6)
    assert expected_x_cp == pytest.approx(0.25142285736172515, rel=1e-6)
    assert breakdown.c_z_alpha[0] == pytest.approx(expected_total_slope, rel=1e-6)
    assert breakdown.x_cp[0] == pytest.approx(expected_x_cp, rel=1e-6)


# -- vectorization over mach ----------------------------------------------------------------------


def test_normal_force_coefficients_is_vectorized_over_a_mach_array() -> None:
    geometry = _beta_fin_geometry(count=4)
    mach = np.array([0.0, 0.3, 0.6, 0.9, 1.0])

    breakdown = normal_force_coefficients(geometry, mach)

    assert breakdown.mach.shape == mach.shape
    for component in breakdown.components:
        assert component.slope.shape == mach.shape
        assert component.station.shape == mach.shape
    assert breakdown.c_z_alpha.shape == mach.shape
    assert breakdown.x_cp.shape == mach.shape
    assert np.all(np.isfinite(breakdown.c_z_alpha))
    assert np.all(np.isfinite(breakdown.x_cp))
