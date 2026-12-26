"""QA of alpha-drag (AD-1..AD-4): oracles recomputed from the OpenRocket Java / thesis formulas with
plain numpy/scipy (no project code on the oracle side), plus smoothness / NaN / range checks."""

from __future__ import annotations

import math

import numpy as np
import pytest
from scipy.integrate import quad

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.lifting import BuildupLiftingAero
from rocket_physics.models.aerodynamics.openrocket.axial import axial_multiplier
from rocket_physics.models.aerodynamics.openrocket.normal_force import (
    fin_cp_fraction,
    normal_force_at_alpha,
)

DEG = math.pi / 180.0
GAMMA = 1.4
MAX_MACH = 3.0


def _rocket_u() -> VehicleGeometry:
    return VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "haack", "shape_parameter": 0},
            "forward_tube": {"length": 1.3221, "diameter": 0.08},
            "fins": {
                "count": 3,
                "root_chord": 0.10,
                "tip_chord": 0.10,
                "semispan": 0.08,
                "sweep_length": 0.0577,
                "thickness": 0.0025,
                "profile": "square",
                "station": 1.5221,
            },
        }
    )


# ---------------- oracle side: written from BarrowmanDragCalculator / FinSetCalc ----------------
def _or_poly1() -> np.ndarray:
    a = 17 * DEG
    # c0 + c1 x + c2 x^2 + c3 x^3 ; f(0)=1, f(a)=1.3, f'(0)=0, f'(a)=0
    m = np.array([[1, 0, 0, 0], [1, a, a**2, a**3], [0, 1, 0, 0], [0, 1, 2 * a, 3 * a**2]])
    return np.linalg.solve(m, [1, 1.3, 0, 0])


def _or_poly2() -> np.ndarray:
    a, b = 17 * DEG, math.pi / 2
    pw = np.arange(5)

    def val(x: float) -> np.ndarray:
        return x**pw

    def d1(x: float) -> np.ndarray:
        return np.array([0, 1, 2 * x, 3 * x**2, 4 * x**3])

    def d2(x: float) -> np.ndarray:
        return np.array([0, 0, 2, 6 * x, 12 * x**2])

    m = np.array([val(a), val(b), d1(a), d1(b), d2(b)])
    return np.linalg.solve(m, [1.3, 0, 0, 0, 0])


def _or_multiplier(aoa: float) -> float:
    aoa_c = min(max(aoa, 0.0), math.pi)
    a = math.pi - aoa_c if aoa_c > math.pi / 2 else aoa_c
    poly = _or_poly1() if a < 17 * DEG else _or_poly2()
    mul = float(np.polyval(poly[::-1], a))
    return mul if aoa < math.pi / 2 else -mul


def _k123(m: float) -> tuple[float, float, float]:
    b = math.sqrt(m * m - 1)
    k1 = 2 / b
    k2 = ((GAMMA + 1) * m**4 - 4 * b**2) / (4 * b**4)
    k3 = (
        (GAMMA + 1) * m**8 + (2 * GAMMA**2 - 7 * GAMMA - 5) * m**6 + 10 * (GAMMA + 1) * m**4 + 8
    ) / (6 * b**7)
    return k1, k2, k3


A_REF = math.pi * 0.04**2
SPAN, CHORD = 0.08, 0.10
A_FIN = SPAN * CHORD
COS_G = math.cos(math.atan2(0.0577 + 0.0 - 0.0, SPAN))  # placeholder, replaced below
# mid-chord line: LE x = 0.0577 at tip, TE at root 0.10, tip TE 0.1577 -> mid-chord offset
# tip mid = 0.0577 + 0.05 = 0.1077 ; root mid = 0.05 -> shift 0.0577
COS_G = SPAN / math.hypot(SPAN, 0.0577)
FIN_FACTOR = 1.5 * 1.0 * (1 + 0.04 / (SPAN + 0.04))


def _fin1_sub(m: float) -> float:
    q = math.sqrt(1 + (1 - m * m) * (SPAN**2 / (A_FIN * COS_G)) ** 2)
    return 2 * math.pi * SPAN**2 / A_REF / (1 + q)


def _fin1_sub_d(m: float) -> float:
    q = math.sqrt(1 + (1 - m * m) * (SPAN**2 / (A_FIN * COS_G)) ** 2)
    return 2 * m * math.pi * SPAN**6 / ((A_FIN * COS_G) ** 2 * A_REF * q * (1 + q) ** 2)


def _or_fin1(m: float, alpha_f: float) -> float:
    if m <= 0.9:
        return _fin1_sub(m)
    k1, k2, k3 = _k123(max(m, 1.5)) if m >= 1.5 else _k123(1.5)
    if m >= 1.5:
        return A_FIN * (k1 + k2 * alpha_f + k3 * alpha_f**2) / A_REF
    sub_v, sub_d = _fin1_sub(0.9), _fin1_sub_d(0.9)
    sup_v = A_FIN * (k1 + k2 * alpha_f + k3 * alpha_f**2) / A_REF
    sup_d = -A_FIN / A_REF * 2 * 1.5 / (1.5**2 - 1) ** 1.5
    a, b = 0.9, 1.5
    pw = np.arange(5)
    mat = np.array(
        [
            a**pw,
            b**pw,
            [0, 1, 2 * a, 3 * a**2, 4 * a**3],
            [0, 1, 2 * b, 3 * b**2, 4 * b**3],
            [0, 0, 2, 6 * a, 12 * a**2],
        ]
    )
    c = np.linalg.solve(mat, [sub_v, sup_v, sub_d, sup_d, 0])
    return float(np.polyval(c[::-1], m))


# ---------------- the tests ----------------
@pytest.mark.parametrize("deg", [0, 2, 5, 10, 15, 17, 20, 30, 45, 60, 80, 90, 100, 135, 170, 180])
def test_axial_multiplier_matches_independent_polyinterpolator(deg: float) -> None:
    got = float(axial_multiplier(np.array(deg * DEG)))
    assert got == pytest.approx(_or_multiplier(deg * DEG), abs=1e-9)


@pytest.mark.parametrize("mach", [1.5, 2.0, 3.0])
def test_fin_slope_s_f_at_alpha_matches_independent(mach: float) -> None:
    geo = _rocket_u()
    # C_N of the fin part only: take the whole rocket minus body parts via two alphas is messy;
    # instead compare total C_N at alpha=10deg with an independent full build-up.
    a = 10 * DEG
    c_n, _ = normal_force_at_alpha(geo, np.array(mach), np.array(a))
    assert float(c_n) == pytest.approx(_or_total_cn(mach, a), rel=1e-6)


def _nose_stuff() -> tuple[float, float, float, float]:
    """Haack(C=0) nose, base radius 0.04, L=0.3: (X of the slope term, A_plan, X_plan, volume)."""
    length, rb = 0.30, 0.04

    def r(x: float) -> float:
        th = math.acos(1 - 2 * x / length)
        return rb * math.sqrt((th - math.sin(2 * th) / 2) / math.pi)

    vol = quad(lambda x: math.pi * r(x) ** 2, 0, length)[0]
    x_cn = length - vol / (math.pi * rb**2)
    a_plan = quad(lambda x: 2 * r(x), 0, length)[0]
    x_plan = quad(lambda x: x * 2 * r(x), 0, length)[0] / a_plan
    return x_cn, a_plan, x_plan, vol


def _or_total_cn(mach: float, alpha: float, with_x: bool = False):  # noqa: ANN202
    x_nose, a_pl_n, x_pl_n, _ = _nose_stuff()
    a_pl_t = 0.08 * 1.3221
    x_pl_t = 0.30 + 1.3221 / 2
    k = 1.1
    sb = 2.0
    af = min(alpha, math.pi - alpha, 20 * DEG)
    a_eff = min(alpha, math.pi - alpha)
    s_f = _or_fin1(mach, af) * FIN_FACTOR
    sa = math.sin(a_eff)
    c_b = sb * sa
    c_g_n = k * a_pl_n / A_REF * sa**2
    c_g_t = k * a_pl_t / A_REF * sa**2
    c_f = s_f * af
    c_n = c_b + c_g_n + c_g_t + c_f
    if not with_x:
        return c_n
    # fin station: p(Ma) from the project only used for X_F (checked separately)
    return c_n, (c_b, x_nose), (c_g_n, x_pl_n), (c_g_t, x_pl_t), (c_f, s_f)


def test_fin_slope_across_transonic_is_continuous_and_matches_oracle() -> None:
    geo = _rocket_u()
    for m in (0.5, 0.85, 0.9, 0.95, 1.0, 1.2, 1.4, 1.5, 1.6, 2.0, 3.0):
        got, _ = normal_force_at_alpha(geo, np.array(m), np.array(10 * DEG))
        assert float(got) == pytest.approx(_or_total_cn(m, 10 * DEG), rel=1e-6), m
    ms = np.linspace(0.8, 1.6, 4001)
    cn = np.array([float(normal_force_at_alpha(geo, np.array(m), np.array(0.1))[0]) for m in ms])
    assert np.all(np.isfinite(cn))
    assert np.max(np.abs(np.diff(cn))) < 5e-3  # no jump at 0.9 / 1.5


def test_x_cp_matches_independent_moment_sum_with_project_fin_station() -> None:
    geo = _rocket_u()
    for m, deg in [(0.3, 5), (0.3, 10), (0.3, 30), (0.95, 10), (2.0, 10), (3.0, 10), (0.3, 170)]:
        a = deg * DEG
        c_n, x_cp = normal_force_at_alpha(geo, np.array(m), np.array(a))
        tot, b, gn, gt, (c_f, _) = _or_total_cn(m, a, with_x=True)
        p = float(fin_cp_fraction(geo, np.array(m)))
        x_f = 1.5221 + (0.0577 / 3) * (0.1 + 0.2) / 0.2 + 0.1 * p
        moment = b[0] * b[1] + gn[0] * gn[1] + gt[0] * gt[1] + c_f * x_f
        assert float(c_n) == pytest.approx(tot, rel=1e-6)
        assert float(x_cp) == pytest.approx(moment / tot, rel=1e-6), (m, deg)


@pytest.mark.parametrize(
    ("mach", "p"),
    [
        (0.5, 0.25),
        (0.75, 0.286696),
        (1.0, 0.352197),
        (1.5, 0.439424),
        (2.0, 0.462576),
        (3.0, 0.478885),
    ],
)
def test_fin_cp_fraction_independent_quintic(mach: float, p: float) -> None:
    # independent: thesis (3.35)/(3.36) with A = 2 s^2 / A_fin = 1.6
    big_a = 2 * SPAN**2 / A_FIN

    def f(m: float) -> float:
        b = math.sqrt(m * m - 1)
        return (big_a * b - 0.67) / (2 * big_a * b - 1)

    def fd(m: float) -> float:
        b = math.sqrt(m * m - 1)
        return 0.34 * big_a * m / (b * (2 * big_a * b - 1) ** 2)

    if mach <= 0.5:
        want = 0.25
    elif mach >= 2:
        want = f(mach)
    else:
        # quintic in t = Ma: Q(.5)=.25 Q'(.5)=0 Q(2)=F(2) Q'(2)=F'(2) Q''(2)=0 ; no Q''' used
        # (5 conditions -> quartic?) use thesis 6 conditions with Q'''(2)=0
        a, b = 0.5, 2.0
        pw = np.arange(6)
        mat = np.array(
            [
                a**pw,
                [0, 1, 2 * a, 3 * a**2, 4 * a**3, 5 * a**4],
                b**pw,
                [0, 1, 2 * b, 3 * b**2, 4 * b**3, 5 * b**4],
                [0, 0, 2, 6 * b, 12 * b**2, 20 * b**3],
                [0, 0, 0, 6, 24 * b, 60 * b**2],
            ]
        )
        c = np.linalg.solve(mat, [0.25, 0, f(2), fd(2), 0, 0])
        want = float(np.polyval(c[::-1], mach))
    assert want == pytest.approx(p, abs=2e-6)  # oracle agrees with the architect table
    geo = _rocket_u()
    assert float(fin_cp_fraction(geo, np.array(mach))) == pytest.approx(want, abs=1e-6)


def test_cn_smooth_in_alpha_and_mach_no_nan() -> None:
    geo = _rocket_u()
    lift = BuildupLiftingAero(geo)
    alphas = np.linspace(0, math.pi, 1801)
    for m in (0.0, 0.3, 0.9, 1.0, 1.2, 1.5, 2.0, MAX_MACH):
        c_n, x_cp = lift.normal_force(np.full_like(alphas, m), alphas)
        assert np.all(np.isfinite(c_n)) and np.all(np.isfinite(x_cp)), m
        assert np.all(c_n >= -1e-12)
        # C_N symmetric about 90 deg
        if m >= 0.05:  # below Ma 0.05 OpenRocket's apogee guard mu=(Ma/.05)^2 acts for alpha>45deg
            np.testing.assert_allclose(c_n, c_n[::-1], atol=1e-9, rtol=1e-9)
            # no jumps: step 0.1 deg
            assert np.max(np.abs(np.diff(c_n))) < 0.2, m
        # x_cp inside the rocket
        assert np.all(x_cp > 0) and np.all(x_cp < 1.7), (m, x_cp.min(), x_cp.max())
    alpha = np.array([0.0, 0.5, math.pi / 2, math.pi])
    ms = np.linspace(0.0, MAX_MACH, 3001)
    for a in alpha:
        c_n, x_cp = lift.normal_force(ms, np.full_like(ms, a))
        assert np.all(np.isfinite(c_n)) and np.all(np.isfinite(x_cp)), a
        keep = ms[1:] > 0.06  # Ma < 0.05: the Galejs apogee guard ramps mu from 0 to 1
        assert np.max(np.abs(np.diff(c_n))[keep]) < 0.1, a  # 1e-3 Mach step


def test_alpha_zero_limit_equals_the_old_slope() -> None:
    geo = _rocket_u()
    lift = BuildupLiftingAero(geo)
    for m in (0.0, 0.3, 0.9, 1.0, 1.4, 2.0, 3.0):
        slope, x_slope = lift.normal_slope(np.array(m))
        a = 1e-5
        c_n, x_cp = lift.normal_force(np.array(m), np.array(a))
        assert float(c_n) / a == pytest.approx(float(slope), rel=1e-4), m
        assert float(x_cp) == pytest.approx(float(x_slope), abs=1e-4), m


def test_mach_above_max_still_errors() -> None:
    geo = _rocket_u()
    lift = BuildupLiftingAero(geo)
    with pytest.raises(ModelError):
        lift.normal_force(np.array(3.01), np.array(0.1))
    with pytest.raises(ModelError):
        lift.normal_slope(np.array(3.5))
    with pytest.raises(ModelError):
        lift.normal_force(np.array(-0.1), np.array(0.1))
    with pytest.raises(ModelError):
        lift.normal_force(np.array(np.nan), np.array(0.1))


def test_axial_multiplier_smooth_and_finite() -> None:
    a = np.linspace(-0.5, math.pi + 0.5, 20001)
    f = axial_multiplier(a)
    assert np.all(np.isfinite(f))
    assert np.max(np.abs(np.diff(f))) < 2e-3
    assert float(axial_multiplier(np.array(math.pi / 2))) == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize(
    ("root", "tip", "span", "sweep"),
    [
        (0.20, 0.0, 0.10, 0.20),  # delta, tip chord 0
        (0.30, 0.05, 0.03, 0.10),  # very low aspect ratio
        (0.10, 0.10, 0.30, 0.0),  # high aspect ratio, no sweep
        (0.15, 0.05, 0.08, 0.40),  # extreme sweep
        (0.12, 0.12, 0.05, 0.0),  # rectangular, low span
    ],
)
def test_odd_fin_planforms_give_finite_smooth_results(
    root: float, tip: float, span: float, sweep: float
) -> None:
    geo = VehicleGeometry.model_validate(
        {
            "nose": {"length": 0.30, "base_diameter": 0.08, "shape": "haack", "shape_parameter": 0},
            "forward_tube": {"length": 1.3221, "diameter": 0.08},
            "fins": {
                "count": 4,
                "root_chord": root,
                "tip_chord": tip,
                "semispan": span,
                "sweep_length": sweep,
                "thickness": 0.003,
                "profile": "square",
                "station": 1.3,
            },
        }
    )
    lift = BuildupLiftingAero(geo)
    ms = np.linspace(0.0, MAX_MACH, 1201)
    for a in (0.0, 0.05, 0.3, 1.0, math.pi / 2, 2.5, math.pi):
        c_n, x_cp = lift.normal_force(ms, np.full_like(ms, a))
        assert np.all(np.isfinite(c_n)) and np.all(np.isfinite(x_cp)), (a, c_n, x_cp)
    p = fin_cp_fraction(geo, ms)
    assert np.all(np.isfinite(p)) and p.min() >= 0.2 and p.max() <= 0.6
    assert np.max(np.abs(np.diff(p))) < 0.02  # no jump along Mach
