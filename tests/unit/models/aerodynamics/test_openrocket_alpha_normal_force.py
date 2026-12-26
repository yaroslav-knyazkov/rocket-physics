"""AD-2, AD-3, AD-4 (`architecture-alpha-drag.md` sections 5.2-5.4, 8.2, 8.3): the OpenRocket fin
slope with Busemann `K1..K3` and the 0.9-1.5 transonic quartic, the fin CP shift with Mach, and the
normal force at angle of attack (body `sin`, Galejs body lift, fin stall).

Formulas are restated here as oracles; the numbers pinned from the architect's section 8 are an
independent re-implementation (rocket "U", the user's `cd_mach_03_same.m` geometry).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket import normal_force as nf
from rocket_physics.models.aerodynamics.openrocket.normal_force import (
    body_lift_terms,
    busemann_coefficients,
    fin_cp_fraction,
    fin_slope_terms,
    normal_force_at_alpha,
    normal_force_coefficients,
)


def _geometry(
    semispan: float = 0.08,
    root: float = 0.10,
    tip: float = 0.10,
    sweep: float = 0.0577,
    station: float = 1.5221,
) -> VehicleGeometry:
    """Rocket U (section 8.3), with the fin planform adjustable."""
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "haack", "shape_parameter": 0},
            "forward_tube": {"length": 1.3221, "diameter": 0.08},
            "fins": {
                "count": 3,
                "root_chord": root,
                "tip_chord": tip,
                "semispan": semispan,
                "sweep_length": sweep,
                "thickness": 0.0025,
                "profile": "square",
                "station": station,
            },
        }
    )


ROCKET_U = _geometry()
#: N/2 * I(N) * K_T(B) of rocket U (section 8.3): 1.5 * 1 * 4/3
FIN_SET_FACTOR = 2.0
DEG = math.pi / 180.0


# -- AD-2: Busemann coefficients -----------------------------------------------------------------


@pytest.mark.parametrize(
    ("mach", "k1", "k2", "k3"),
    [
        (1.5, 1.788854, 1.144000, 5.119797),
        (1.55, 1.688801, 1.047635, 3.857217),
        (2.0, 1.154701, 0.733333, 1.105091),
        (2.5, 0.872872, 0.659864, 0.980908),
        (3.0, 0.707107, 0.634375, 1.124060),
    ],
)
def test_busemann_coefficients_match_the_closed_form_table(
    mach: float, k1: float, k2: float, k3: float
) -> None:
    got = busemann_coefficients(np.array([mach]))
    np.testing.assert_allclose([g[0] for g in got], [k1, k2, k3], rtol=1e-5)


def test_busemann_coefficients_agree_with_the_thesis_formulas_written_out() -> None:
    mach = np.linspace(1.2, 3.0, 19)
    g = 1.4
    b = np.sqrt(mach**2 - 1.0)
    k1 = 2.0 / b
    k2 = ((g + 1) * mach**4 - 4 * b**2) / (4 * b**4)
    k3 = ((g + 1) * mach**8 + (2 * g**2 - 7 * g - 5) * mach**6 + 10 * (g + 1) * mach**4 + 8) / (
        6 * b**7
    )
    got = busemann_coefficients(mach)
    for a, e in zip(got, (k1, k2, k3), strict=True):
        np.testing.assert_allclose(a, e, rtol=1e-13)


# -- AD-2: the fin slope (single fin = fin set / factor) -----------------------------------------


def _single(mach: float, alpha_f_deg: float) -> float:
    s0, s1, s2 = (t[0] for t in fin_slope_terms(ROCKET_U, np.array([mach])))
    a = alpha_f_deg * DEG
    return (s0 + s1 * a + s2 * a * a) / FIN_SET_FACTOR


@pytest.mark.parametrize(
    ("mach", "at_zero", "at_ten"),
    [
        (0.5, 3.45546, 3.45546),
        (0.9, 3.83048, 3.83048),
        (1.0, 3.95906, 3.96823),
        (1.2, 3.87258, 4.04946),
        (1.5, 2.84705, 3.41304),
        (2.0, 1.83776, 2.09504),
        (3.0, 1.12540, 1.35611),
    ],
)
def test_single_fin_slope_matches_the_architect_table(
    mach: float, at_zero: float, at_ten: float
) -> None:
    assert _single(mach, 0.0) == pytest.approx(at_zero, rel=1e-5)
    assert _single(mach, 10.0) == pytest.approx(at_ten, rel=1e-5)


def test_subsonic_fin_slope_has_no_alpha_terms_and_is_unchanged_below_mach_0_9() -> None:
    mach = np.array([0.0, 0.3, 0.6, 0.9])
    s0, s1, s2 = fin_slope_terms(ROCKET_U, mach)
    assert np.all(s1 == 0.0) and np.all(s2 == 0.0)
    # the slope the old code gave at alpha -> 0, restated: (3.40) x N/2 x I x K_T
    semispan, area, ref = 0.08, 0.008, math.pi / 4 * 0.08**2
    gamma_c = ROCKET_U.midchord_sweep_angle
    beta = np.sqrt(1.0 - mach**2)
    radical = beta * semispan**2 / (area * math.cos(gamma_c))
    single = 2 * math.pi * semispan**2 / ref / (1.0 + np.sqrt(1.0 + radical**2))
    np.testing.assert_allclose(s0, single * 1.5 * 1.0 * (1.0 + 0.04 / 0.12), rtol=1e-12)


def test_the_quartic_has_the_five_openrocket_conditions() -> None:
    h = 1e-6

    def slope(m: float) -> float:
        return fin_slope_terms(ROCKET_U, np.array([m]))[0][0] / FIN_SET_FACTOR

    # P'(0.9) = subD of the architect, = a central difference of (3.40)
    assert (slope(0.9) - slope(0.9 - h)) / h == pytest.approx(1.4753911, rel=1e-4)
    # C1 at both ends
    for m in (0.9, 1.5):
        left = (slope(m) - slope(m - h)) / h
        right = (slope(m + h) - slope(m)) / h
        assert left == pytest.approx(right, rel=1e-4)
    # P'(1.5) = dK1/dMa * A_fin/A_ref
    ref = math.pi / 4 * 0.08**2
    assert (slope(1.5 + h) - slope(1.5)) / h == pytest.approx(
        -(0.008 / ref) * 2 * 1.5 / (1.5**2 - 1) ** 1.5, rel=1e-4
    )
    # P''(0.9) = 0, and the subsonic side is curved: compare the second differences
    h2 = 1e-3
    second_right = (slope(0.9 + 2 * h2) - 2 * slope(0.9 + h2) + slope(0.9)) / h2**2
    assert abs(second_right) < 0.5 * abs(
        (slope(0.9) - 2 * slope(0.9 - h2) + slope(0.9 - 2 * h2)) / h2**2
    )


def test_the_quartic_is_continuous_in_value_at_the_ends() -> None:
    for m in (0.9, 1.5):
        below = fin_slope_terms(ROCKET_U, np.array([m - 1e-9]))
        above = fin_slope_terms(ROCKET_U, np.array([m + 1e-9]))
        for b, a in zip(below, above, strict=True):
            assert b[0] == pytest.approx(a[0], rel=1e-6, abs=1e-6)


def test_fin_slope_still_refuses_mach_above_three() -> None:
    with pytest.raises(ModelError):
        fin_slope_terms(ROCKET_U, np.array([0.5, 3.01]))


# -- AD-3: the fin CP shift -----------------------------------------------------------------------

_SUBSONIC_CP = 0.25


def _f_cp(x: float) -> float:
    """OpenRocket's regularised supersonic CP, `x = A beta`."""
    if x <= 0.84:
        return 0.25
    if x >= 1.0:
        return (x - 0.67) / (2 * x - 1)
    width = 0.16
    t = (x - 0.84) / width
    pos, grad = 0.33, 0.34
    return (
        (2 * t**3 - 3 * t**2 + 1) * 0.25
        + (-2 * t**3 + 3 * t**2) * pos
        + (t**3 - t**2) * width * grad
    )


def _f_cp_gradient(x: float) -> float:
    if x <= 0.84:
        return 0.0
    if x >= 1.0:
        return 0.34 / (2 * x - 1) ** 2
    width = 0.16
    t = (x - 0.84) / width
    return ((6 * t**2 - 6 * t) * 0.25 + (-(6 * t**2 - 6 * t)) * 0.33) / width + (
        3 * t**2 - 2 * t
    ) * 0.34


def _p_oracle(aspect: float, mach: float) -> float:
    if mach <= 0.5:
        return 0.25
    if mach >= 2.0:
        return _f_cp(aspect * math.sqrt(mach**2 - 1.0))
    x2 = aspect * math.sqrt(3.0)
    delta = _f_cp(x2) - 0.25
    if delta <= 0.0:
        return 0.25
    sigma = x2 * _f_cp_gradient(x2)
    t = (mach - 0.5) / 1.5
    if sigma <= 5.0 / 3.0 * delta:
        return (
            0.25
            + (10 * delta - 6 * sigma) * t**2
            + (-20 * delta + 14 * sigma) * t**3
            + (15 * delta - 11 * sigma) * t**4
            + (3 * sigma - 4 * delta) * t**5
        )
    base = t**3 * (10.0 / 3.0 - 10.0 / 3.0 * t + t**2)
    return 0.25 + delta * base ** (sigma / (5.0 / 3.0 * delta))


@pytest.mark.parametrize(
    ("mach", "p"),
    [
        (0.5, 0.250000),
        (0.75, 0.286696),
        (1.0, 0.352197),
        (1.5, 0.439424),
        (2.0, 0.462576),
        (2.5, 0.473153),
        (3.0, 0.478885),
    ],
)
def test_fin_cp_fraction_matches_the_architect_table_for_aspect_ratio_1_6(
    mach: float, p: float
) -> None:
    assert fin_cp_fraction(ROCKET_U, np.array([mach]))[0] == pytest.approx(p, abs=2e-6)


def test_fin_cp_fraction_is_a_quarter_chord_up_to_mach_half() -> None:
    p = fin_cp_fraction(ROCKET_U, np.linspace(0.0, 0.5, 11))
    assert np.all(p == 0.25)


def test_fin_station_at_quarter_chord_is_the_old_value() -> None:
    comps = normal_force_coefficients(ROCKET_U, np.array([0.3])).components
    fins = next(c for c in comps if c.name == "fins")
    assert fins.station[0] == pytest.approx(1.575950, abs=1e-6)


def test_the_quintic_branch_is_c1_at_half_and_c3_at_two() -> None:
    def p(m: float) -> float:
        return float(fin_cp_fraction(ROCKET_U, np.array([m]))[0])

    h = 1e-5
    assert (p(0.5 + h) - p(0.5)) / h == pytest.approx(0.0, abs=1e-3)  # zero slope at 0.5
    # slope continuous at Ma 2
    left, right = (p(2.0) - p(2.0 - h)) / h, (p(2.0 + h) - p(2.0)) / h
    assert left == pytest.approx(right, rel=2e-3)
    # the curvature vanishes at 2 from below (Q'' = 0): second difference is small against the
    # curvature scale `delta / dt^2` of the quintic
    g = 1e-3
    second_left = (p(2.0) - 2 * p(2.0 - g) + p(2.0 - 2 * g)) / g**2
    assert abs(second_left) < 1e-2


@pytest.mark.parametrize("semispan", [0.025, 0.05, 0.10, 0.20, 0.40, 0.02])
def test_fin_cp_fraction_follows_the_openrocket_curve_and_is_monotone(semispan: float) -> None:
    geometry = _geometry(semispan=semispan, sweep=0.0)
    aspect = 4.0 * semispan / 0.2
    mach = np.linspace(0.0, 3.0, 301)
    got = fin_cp_fraction(geometry, mach)
    expected = np.array([_p_oracle(aspect, float(m)) for m in mach])
    np.testing.assert_allclose(got, expected, atol=1e-12)
    assert np.all(np.diff(got) >= -1e-12)


def test_the_cp_shift_branch_is_named_per_geometry() -> None:
    def branch(semispan: float) -> str:
        geometry = _geometry(semispan=semispan, sweep=0.0)
        return normal_force_coefficients(geometry, np.array([1.0])).fin_cp_shift

    assert branch(0.08) == "thesis quintic"
    assert branch(0.02).startswith("constant")  # A = 0.4: no shift below Mach 2


def test_the_fin_station_uses_the_true_mac_not_the_mean_chord() -> None:
    geometry = _geometry(semispan=0.08, root=0.12, tip=0.04, sweep=0.03, station=1.5)
    c_r, c_t, x_t = 0.12, 0.04, 0.03
    c_mac = 2.0 / 3.0 * (c_r**2 + c_r * c_t + c_t**2) / (c_r + c_t)
    assert c_mac != pytest.approx((c_r + c_t) / 2, rel=1e-3)
    x_le = x_t / 3.0 * (c_r + 2 * c_t) / (c_r + c_t)
    aspect = 4.0 * 0.08 / (c_r + c_t)
    comps = normal_force_coefficients(geometry, np.array([3.0])).components
    fins = next(c for c in comps if c.name == "fins")
    expected = 1.5 + x_le + c_mac * _p_oracle(aspect, 3.0)
    assert fins.station[0] == pytest.approx(expected, abs=1e-12)


# -- AD-4: normal force at angle of attack ------------------------------------------------------


@pytest.mark.parametrize(
    ("mach", "alpha_deg", "c_n", "x_cp"),
    [
        (0.3, 5.0, 0.964487, 1.168702),
        (0.3, 10.0, 2.325119, 1.116726),
        (0.3, 30.0, 9.995083, 0.958380),
        (0.3, 170.0, 2.325119, 1.116726),
        (0.95, 10.0, 2.510766, 1.155519),
        (1.2, 10.0, 2.561897, 1.167323),
        (2.0, 10.0, 1.879677, 1.016170),
        (3.0, 10.0, 1.621740, 0.924233),
    ],
)
def test_normal_force_matches_the_architect_table(
    mach: float, alpha_deg: float, c_n: float, x_cp: float
) -> None:
    got_c_n, got_x_cp = normal_force_at_alpha(
        ROCKET_U, np.array([mach]), np.array([alpha_deg * DEG])
    )
    assert got_c_n[0] == pytest.approx(c_n, rel=1e-5)
    assert got_x_cp[0] == pytest.approx(x_cp, abs=2e-6)


def test_the_small_alpha_limit_is_the_slope_and_cp_of_the_breakdown() -> None:
    mach = np.array([0.3, 0.8, 1.2, 2.0, 3.0])
    breakdown = normal_force_coefficients(ROCKET_U, mach)
    c_n, x_cp = normal_force_at_alpha(ROCKET_U, mach, np.full(5, 1e-9))
    np.testing.assert_allclose(c_n / 1e-9, breakdown.c_z_alpha, rtol=1e-7)
    np.testing.assert_allclose(x_cp, breakdown.x_cp, atol=1e-7)
    # the section 8.3 values at the limit
    assert breakdown.c_z_alpha[0] == pytest.approx(8.742275, rel=1e-6)
    assert breakdown.x_cp[0] == pytest.approx(1.249731, abs=1e-6)
    two = normal_force_coefficients(ROCKET_U, np.array([2.0]))
    assert two.c_z_alpha[0] == pytest.approx(5.675526, rel=1e-6)
    assert two.x_cp[0] == pytest.approx(1.087226, abs=1e-6)


def test_alpha_zero_gives_zero_force_and_the_limit_cp() -> None:
    c_n, x_cp = normal_force_at_alpha(ROCKET_U, np.array([0.3]), np.array([0.0]))
    assert c_n[0] == 0.0
    assert x_cp[0] == pytest.approx(1.249731, abs=1e-6)


def test_alpha_pi_gives_zero_force_and_a_finite_cp() -> None:
    c_n, x_cp = normal_force_at_alpha(ROCKET_U, np.array([0.3, 2.0]), np.full(2, math.pi))
    assert np.all(c_n == 0.0)
    assert np.all(np.isfinite(x_cp))
    assert x_cp[0] == pytest.approx(1.249731, abs=1e-6)


def test_the_normal_force_is_symmetric_about_90_degrees() -> None:
    alpha = np.radians(np.array([3.0, 20.0, 45.0, 80.0]))
    mach = np.full(4, 0.7)
    a = normal_force_at_alpha(ROCKET_U, mach, alpha)
    b = normal_force_at_alpha(ROCKET_U, mach, math.pi - alpha)
    np.testing.assert_allclose(a[0], b[0], rtol=1e-13)
    np.testing.assert_allclose(a[1], b[1], rtol=1e-12)


def _body_parts(alpha: float, mu: float = 1.0) -> float:
    """Potential body lift + Galejs, from the geometry (not from the code under test):
    `S_b sin a + mu K sum(A_plan/A_ref) sin^2 a`, `S_b = 2` (nose of unit area ratio, tube 0)."""
    ref = math.pi / 4 * 0.08**2
    plan = 0.08 * 1.3221 / ref  # tube: d L / A_ref
    nose_plan = 3.109341  # section 8.3 (quadrature, no closed form for the haack nose)
    return 2.0 * math.sin(alpha) + mu * 1.1 * (plan + nose_plan) * math.sin(alpha) ** 2


def test_the_fin_part_stalls_at_20_degrees() -> None:
    mach = np.array([0.3])
    s0 = fin_slope_terms(ROCKET_U, mach)[0][0]

    def fin_part(deg: float) -> float:
        c_n = normal_force_at_alpha(ROCKET_U, mach, np.array([deg * DEG]))[0][0]
        return c_n - _body_parts(deg * DEG)

    assert fin_part(20.0) == pytest.approx(s0 * 20 * DEG, rel=1e-5)
    assert fin_part(60.0) == pytest.approx(s0 * 20 * DEG, rel=1e-5)  # no more fin growth
    assert fin_part(10.0) == pytest.approx(s0 * 10 * DEG, rel=1e-5)


def test_galejs_apogee_guard_scales_the_body_lift_at_low_mach() -> None:
    alpha = 60 * DEG
    s0 = fin_slope_terms(ROCKET_U, np.array([0.02]))[0][0]
    low = normal_force_at_alpha(ROCKET_U, np.array([0.02]), np.array([alpha]))[0][0]
    assert low == pytest.approx(_body_parts(alpha, mu=(0.02 / 0.05) ** 2) + s0 * 20 * DEG, rel=1e-5)
    # the guard needs alpha > 45 degrees: at 40 degrees it is off
    low_40 = normal_force_at_alpha(ROCKET_U, np.array([0.02]), np.array([40 * DEG]))[0][0]
    assert low_40 == pytest.approx(_body_parts(40 * DEG) + s0 * 20 * DEG, rel=1e-5)


def test_body_lift_terms_match_the_section_8_3_ratios_and_closed_forms() -> None:
    terms = {name: (ratio, x) for name, ratio, x in body_lift_terms(ROCKET_U)}
    assert terms["nose"][0] == pytest.approx(3.109341, rel=1e-5)
    assert terms["nose"][1] == pytest.approx(0.185905, abs=1e-6)
    assert terms["forward_tube"][0] == pytest.approx(21.041875, rel=1e-5)
    assert terms["forward_tube"][1] == pytest.approx(0.961050, abs=1e-6)
    # tube closed form: A_plan = d L, centroid at mid-length
    ref = math.pi / 4 * 0.08**2
    assert terms["forward_tube"][0] == pytest.approx(0.08 * 1.3221 / ref, rel=1e-13)
    assert terms["forward_tube"][1] == pytest.approx(0.30 + 1.3221 / 2, rel=1e-13)


def test_a_transition_has_the_frustum_planform_closed_form() -> None:
    geometry = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.2, "base_diameter": 0.06, "shape": "conical"},
            "forward_tube": {"length": 0.5, "diameter": 0.06},
            "mid_transition": {"length": 0.1, "fore_diameter": 0.06, "aft_diameter": 0.1},
            "aft_tube": {"length": 0.4, "diameter": 0.1},
            "fins": {
                "count": 3,
                "root_chord": 0.1,
                "tip_chord": 0.05,
                "semispan": 0.08,
                "sweep_length": 0.03,
                "thickness": 0.003,
                "profile": "square",
                "station": 1.0,
            },
        }
    )
    ratio, x_plan = {n: (r, x) for n, r, x in body_lift_terms(geometry)}["mid_transition"]
    d1, d2, length, start = 0.06, 0.1, 0.1, 0.7
    assert ratio == pytest.approx((d1 + d2) * length / 2 / geometry.reference_area, rel=1e-13)
    assert x_plan == pytest.approx(start + length * (d1 + 2 * d2) / (3 * (d1 + d2)), rel=1e-13)


def test_the_conical_nose_planform_closed_form() -> None:
    geometry = _geometry()
    cone = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.3, "base_diameter": 0.08, "shape": "conical"},
            "forward_tube": {"length": 1.3221, "diameter": 0.08},
            "fins": geometry.fins.model_dump(),
        }
    )
    ratio, x_plan = {n: (r, x) for n, r, x in body_lift_terms(cone)}["nose"]
    # a cone's planform is a triangle: area d L / 2, centroid at 2/3 L
    assert ratio == pytest.approx(0.08 * 0.3 / 2 / cone.reference_area, rel=1e-8)
    assert x_plan == pytest.approx(0.2, rel=1e-8)


def test_module_constants_follow_the_architecture() -> None:
    assert nf.SUBSONIC_END_MACH == 0.9
    assert nf.SUPERSONIC_START_MACH == 1.5
    assert nf.FIN_STALL_ANGLE == pytest.approx(20 * DEG)
    assert nf.MAX_MACH == 3.0
