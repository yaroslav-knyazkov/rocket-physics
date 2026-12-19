"""`models/aerodynamics/openrocket/nose_wave.py` (RP-022, OpenRocket-aerodynamics stage, §7.3):
`nose_pressure_cd`'s route selection by `NoseShape`, (3.86)/(3.87)/(B.3)-(B.9).

Every hand-computed expected value below is an independent, standalone evaluation of the
governing equations (written out again in this file, not obtained by calling anything in
`nose_wave.py`) -- the same convention `test_openrocket_friction.py`/`test_openrocket_flow.py`
use. `fineness=3.0` is used for several checks specifically because it is the Stoney tables' own
calibration fineness: (B.9)'s exponent `log4(f_N + 1)` is exactly `1` there, so the whole
expression collapses to the raw `C_3` table value -- a strong, independent sanity invariant,
not just a convenient round number.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.nose_wave import nose_pressure_cd

# -- conical: one hand-computed value per Mach regime (fineness=3.0, joint_angle_deg=0.0) -------


def _conical_closed_form(sin_eps: float, mach: float) -> float:
    beta = math.sqrt(abs(mach**2 - 1.0))
    return 2.1 * sin_eps**2 + 0.5 * sin_eps / beta


def test_conical_subsonic_branch_matches_a_hand_computed_value() -> None:
    # fineness=3.0: eps = atan(1/6), sin(eps) = 0.16439898730535726 (standalone calculation).
    # a, b fitted to match the generalized (B.4) closed form's value+derivative at Ma=0.8
    # (module docstring's judgment call): exponent=1.2570148270137873,
    # coefficient=0.2564910928378854 -- both independently recomputed here, not imported.
    coefficient, exponent = 0.2564910928378854, 1.2570148270137873
    expected = coefficient * 0.5**exponent  # cd_m0=0 at joint_angle_deg=0.0
    result = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([0.5]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_conical_transonic_bridge_matches_a_hand_computed_value() -> None:
    # The quadratic in t=Ma-1 through (B.6)/(B.5)@Ma=1 and the closed form@Ma=1.3:
    # a=-5.195399133958904, b=1.529667510578869, c=0.16439898730535726 (standalone).
    a_coeff, b_coeff, c_coeff = -5.195399133958904, 1.529667510578869, 0.16439898730535726
    t = 1.15 - 1.0
    expected = a_coeff * t**2 + b_coeff * t + c_coeff
    result = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([1.15]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_conical_supersonic_branch_matches_a_hand_computed_value() -> None:
    # (B.4): 2.1*sin(eps)**2 + 0.5*sin(eps)/sqrt(Ma**2-1), standalone calculation at Ma=2.0.
    sin_eps = 0.16439898730535726
    expected = 2.1 * sin_eps**2 + 0.5 * sin_eps / math.sqrt(2.0**2 - 1.0)
    result = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([2.0]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


# -- conical: branch-boundary tests at Ma=0.8, 1.0, 1.3 ------------------------------------------


def test_conical_subsonic_branch_reproduces_its_own_fit_target_exactly_at_mach_0_8() -> None:
    # By construction, (3.87) is fitted so its value at Ma=0.8 equals the generalized (B.4)
    # closed form there -- not an independent check of the fit's correctness, but a check that
    # the implementation actually achieves what it was built to achieve.
    sin_eps = 0.16439898730535726
    expected = _conical_closed_form(sin_eps, 0.8)
    result = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([0.8]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_conical_bridge_reproduces_the_b6_value_exactly_at_mach_1_0() -> None:
    sin_eps = 0.16439898730535726
    result = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([1.0]))
    assert result[0] == pytest.approx(sin_eps, rel=1e-9)


def test_conical_bridge_and_supersonic_branches_agree_exactly_at_mach_1_3() -> None:
    sin_eps = 0.16439898730535726
    expected = 2.1 * sin_eps**2 + 0.5 * sin_eps / math.sqrt(1.3**2 - 1.0)
    result = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([1.3]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_conical_has_only_a_small_real_discontinuity_between_subsonic_and_bridge_at_mach_1() -> (
    None
):
    # (3.87) is fit at Ma=0.8, not Ma=1 -- the two branches are not required to agree at their
    # own Ma=1 seam, the same "kink is real and expected" framing friction.py's own Ma=1 switch
    # already documents in this codebase. Must stay finite and modest, not blow up.
    just_below = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([0.999999999]))[0]
    just_above = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([1.000000001]))[0]
    assert np.isfinite(just_below)
    assert np.isfinite(just_above)
    assert abs(just_above - just_below) < 0.2


def test_conical_raises_model_error_when_the_387_fit_target_collapses_to_zero() -> None:
    # fineness=3.0's own fit_value at Ma=0.8 is 0.19375591284455448 -- choosing joint_angle_deg
    # so that (3.86)'s C_D,M=0 equals that exact value (standalone: asin(sqrt(0.19375.../0.8)))
    # forces (3.87)'s own fit target to exactly 0, which cannot be fit with a finite exponent.
    degenerate_joint_angle_deg = 29.480874237329434
    with pytest.raises(ModelError):
        nose_pressure_cd("conical", 0.0, 3.0, degenerate_joint_angle_deg, np.array([0.5]))


def test_conical_raises_model_error_rather_than_diverging_when_the_fit_target_is_negative() -> None:
    # Code-review finding: a joint_angle_deg large enough to push (3.86)'s C_D,M=0 PAST the
    # Ma=0.8 fit value (not just near it) makes the (3.87) fit target negative, which flips the
    # fitted exponent negative too -- coefficient * Ma**exponent then diverges to -inf at Ma=0.0
    # (an ordinary input, not discarded by any np.where) instead of raising. The old guard only
    # caught abs(target) < _MIN_FIT_TARGET, missing this clearly-negative case entirely.
    with pytest.raises(ModelError):
        nose_pressure_cd("conical", 0.0, 3.0, 60.0, np.array([0.0, 0.3, 0.8]))


# -- ogive: the 0.82-family factor applies only here ---------------------------------------------


@pytest.mark.parametrize(
    ("kappa", "mach"),
    [
        (0.3, 0.5),  # subsonic branch
        (0.3, 1.15),  # transonic bridge branch
        (0.5, 2.0),  # supersonic branch
        (0.7, 2.0),
        (1.0, 2.0),
        (0.0, 2.0),
    ],
)
def test_ogive_result_divided_by_conical_result_equals_the_b8_shape_factor(
    kappa: float, mach: float
) -> None:
    fineness, joint_angle_deg = 3.0, 0.0
    expected_factor = 0.72 * (kappa - 0.5) ** 2 + 0.82
    ogive = nose_pressure_cd("ogive", kappa, fineness, joint_angle_deg, np.array([mach]))[0]
    conical = nose_pressure_cd("conical", 0.0, fineness, joint_angle_deg, np.array([mach]))[0]
    assert ogive / conical == pytest.approx(expected_factor, rel=1e-9)


def test_ogive_factor_is_exactly_082_at_kappa_0_5() -> None:
    fineness, joint_angle_deg, mach = 3.0, 0.0, 2.0
    ogive = nose_pressure_cd("ogive", 0.5, fineness, joint_angle_deg, np.array([mach]))[0]
    conical = nose_pressure_cd("conical", 0.0, fineness, joint_angle_deg, np.array([mach]))[0]
    assert ogive / conical == pytest.approx(0.82, rel=1e-12)


def test_ogive_factor_is_exactly_one_at_kappa_0_and_kappa_1() -> None:
    fineness, joint_angle_deg, mach = 3.0, 0.0, 2.0
    conical = nose_pressure_cd("conical", 0.0, fineness, joint_angle_deg, np.array([mach]))[0]
    for kappa in (0.0, 1.0):
        ogive = nose_pressure_cd("ogive", kappa, fineness, joint_angle_deg, np.array([mach]))[0]
        assert ogive == pytest.approx(conical, rel=1e-9)


def test_the_082_factor_does_not_appear_for_any_other_shape() -> None:
    # A direct regression against the architecture's own warning: this is the exact bug the
    # MATLAB reference code has (misapplying (B.8)'s 0.82 to a Haack nose). Haack at parameter
    # C=0.5 (the blend midpoint) must NOT equal 0.82 times anything resembling a conical curve.
    fineness, mach = 3.0, 1.3
    haack = nose_pressure_cd("haack", 0.5, fineness, 0.0, np.array([mach]))[0]
    conical = nose_pressure_cd("conical", 0.0, fineness, 0.0, np.array([mach]))[0]
    assert haack / conical != pytest.approx(0.82, rel=1e-3)
    assert haack / conical != pytest.approx(0.72 * (0.0) ** 2 + 0.82, rel=1e-3)


# -- ellipsoid: direct (B.9), no parameter interpolation -----------------------------------------


def test_ellipsoid_at_the_stoney_calibration_fineness_equals_the_raw_table_value() -> None:
    # fineness=3.0 makes (B.9)'s exponent exactly 1 -- the whole expression collapses to C_3
    # itself. Ma=1.5 interpolates linearly between the table's own (1.4, 0.148)/(1.6, 0.152).
    expected = 0.148 + (0.152 - 0.148) * (1.5 - 1.4) / (1.6 - 1.4)
    result = nose_pressure_cd("ellipsoid", 0.0, 3.0, 0.0, np.array([1.5]))
    assert result[0] == pytest.approx(expected, rel=1e-9)
    assert result[0] == pytest.approx(0.15, rel=1e-9)


def test_ellipsoid_at_a_non_calibration_fineness_matches_a_hand_computed_b9_value() -> None:
    # fineness=6.0, Ma=1.5 -- standalone (B.9) calculation using C_0=stagnation_cd(1.5) and
    # C_3=0.15 (the same interpolated value as above).
    mach = 1.5
    c0 = 0.85 * (1.84 - 0.76 / mach**2 + 0.166 / mach**4 + 0.035 / mach**6)
    c3 = 0.15
    log4_exponent = math.log(6.0 + 1.0) / math.log(4.0)
    expected = c0 * (c3 / c0) ** log4_exponent
    result = nose_pressure_cd("ellipsoid", 0.0, 6.0, 0.0, np.array([mach]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


# -- power: breakpoints reproduce their own node exactly, plus one interior blend ----------------


def test_power_at_parameter_0_reproduces_the_stagnation_curve_exactly() -> None:
    mach = 2.0
    expected = 0.85 * (1.84 - 0.76 / mach**2 + 0.166 / mach**4 + 0.035 / mach**6)
    result = nose_pressure_cd("power", 0.0, 3.0, 0.0, np.array([mach]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_power_at_parameter_0_25_reproduces_the_x14_node_exactly() -> None:
    # fineness=3.0 (calibration): (B.9) collapses to the raw X14_C3 table value at Ma=2.0.
    expected = 0.2165  # interpolated between (1.8, 0.206) and (2.2, 0.227), standalone.
    result = nose_pressure_cd("power", 0.25, 3.0, 0.0, np.array([2.0]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_power_at_parameter_0_5_reproduces_the_x12_node_exactly() -> None:
    expected = 0.07  # interpolated between (1.1, 0.059) and (1.2, 0.081) at Ma=1.15, standalone.
    result = nose_pressure_cd("power", 0.5, 3.0, 0.0, np.array([1.15]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_power_at_parameter_0_75_reproduces_the_x34_node_exactly() -> None:
    expected = 0.094  # interpolated between (1.4, 0.098) and (1.6, 0.090) at Ma=1.5, standalone.
    result = nose_pressure_cd("power", 0.75, 3.0, 0.0, np.array([1.5]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_power_at_parameter_1_reproduces_the_conical_route_exactly() -> None:
    conical = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([2.0]))[0]
    result = nose_pressure_cd("power", 1.0, 3.0, 0.0, np.array([2.0]))
    assert result[0] == pytest.approx(conical, rel=1e-9)


def test_power_interior_blend_between_x12_and_x34_matches_a_hand_computed_value() -> None:
    # parameter=0.6, between the X12 (0.5) and X34 (0.75) breakpoints, fineness=6, Ma=1.5 --
    # standalone (B.9) evaluation of both node curves, then a standalone linear blend.
    expected = 0.02977291378258574
    result = nose_pressure_cd("power", 0.6, 6.0, 0.0, np.array([1.5]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


# -- parabolic: breakpoints reproduce their own node exactly, plus one interior blend ------------


def test_parabolic_at_parameter_0_reproduces_the_conical_route_exactly() -> None:
    conical = nose_pressure_cd("conical", 0.0, 3.0, 0.0, np.array([2.0]))[0]
    result = nose_pressure_cd("parabolic", 0.0, 3.0, 0.0, np.array([2.0]))
    assert result[0] == pytest.approx(conical, rel=1e-9)


def test_parabolic_at_parameter_0_5_reproduces_the_parabolic12_node_exactly() -> None:
    expected = 0.1125  # interpolated between (1.1, 0.125) and (1.3, 0.100) at Ma=1.2, standalone.
    result = nose_pressure_cd("parabolic", 0.5, 3.0, 0.0, np.array([1.2]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_parabolic_at_parameter_0_75_reproduces_the_parabolic34_node_exactly() -> None:
    expected = 0.10175  # between (1.2, 0.106) and (1.4, 0.089) at Ma=1.25, standalone.
    result = nose_pressure_cd("parabolic", 0.75, 3.0, 0.0, np.array([1.25]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_parabolic_at_parameter_1_reproduces_the_parabolic_full_node_exactly() -> None:
    expected = 0.1175  # between (1.2, 0.119) and (1.4, 0.113) at Ma=1.25, standalone.
    result = nose_pressure_cd("parabolic", 1.0, 3.0, 0.0, np.array([1.25]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_parabolic_interior_blend_between_parabolic12_and_parabolic34_matches_a_hand_value() -> (
    None
):
    expected = 0.02992602244353689
    result = nose_pressure_cd("parabolic", 0.6, 6.0, 0.0, np.array([1.5]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


# -- haack: breakpoints reproduce their own node exactly, plus one interior blend ----------------


def test_haack_at_parameter_0_reproduces_the_von_karman_node_exactly() -> None:
    expected = 0.088  # interpolated between (1.2, 0.081) and (1.4, 0.095) at Ma=1.3, standalone.
    result = nose_pressure_cd("haack", 0.0, 3.0, 0.0, np.array([1.3]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_haack_at_parameter_1_reproduces_the_lv_haack_node_exactly() -> None:
    expected = 0.107  # interpolated between (1.2, 0.100) and (1.4, 0.114) at Ma=1.3, standalone.
    result = nose_pressure_cd("haack", 1.0, 3.0, 0.0, np.array([1.3]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_haack_interior_blend_matches_a_hand_computed_value() -> None:
    # parameter=0.5, fineness=6.0, Ma=1.3 -- standalone (B.9) evaluation of both node curves.
    expected = 0.035052854180813234
    result = nose_pressure_cd("haack", 0.5, 6.0, 0.0, np.array([1.3]))
    assert result[0] == pytest.approx(expected, rel=1e-9)


def test_haack_ignores_joint_angle_deg() -> None:
    result_a = nose_pressure_cd("haack", 0.5, 3.0, 0.0, np.array([1.3]))
    result_b = nose_pressure_cd("haack", 0.5, 3.0, 20.0, np.array([1.3]))
    assert result_a[0] == pytest.approx(result_b[0], rel=1e-12)


# -- vectorization ---------------------------------------------------------------------------


def test_nose_pressure_cd_is_vectorized_over_a_mixed_regime_batch() -> None:
    mach = np.array([0.5, 1.15, 2.0])
    result = nose_pressure_cd("conical", 0.0, 3.0, 0.0, mach)
    assert result.shape == mach.shape
    assert np.all(np.isfinite(result))
