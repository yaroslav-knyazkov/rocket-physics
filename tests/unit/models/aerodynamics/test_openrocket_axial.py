"""`models/aerodynamics/openrocket/axial.py` (AD-1, `architecture-alpha-drag.md` 5.1 and 8.1):
OpenRocket's signed axial multiplier `f(alpha)` that turns `C_D0` into the body-axis `C_A`.

The pinned values are the architect's independent re-implementation (section 8.1); the formula is
restated here as the oracle (TDD: formula in the test, numbers as regression pins).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.models.aerodynamics.openrocket.axial import axial_multiplier

_STAR = math.radians(17.0)

_TABLE_DEG = [0, 2, 5, 10, 15, 17, 20, 30, 45, 60, 80, 90, 100, 135, 170, 180]
_TABLE_F = [
    1.000000,
    1.011480,
    1.062589,
    1.189294,
    1.288520,
    1.300000,
    1.287537,
    1.107449,
    0.654921,
    0.249670,
    0.011994,
    0.000000,
    -0.011994,
    -0.654921,
    -1.189294,
    -1.000000,
]


def _oracle(alpha: float) -> float:
    """5.1, scalar, written out again."""
    a_c = min(max(alpha, 0.0), math.pi)
    a = a_c if a_c <= math.pi / 2 else math.pi - a_c
    if a < _STAR:
        t = a / _STAR
        f = 1.0 + 0.3 * t**2 * (3.0 - 2.0 * t)
    else:
        u = (math.pi / 2 - a) / (math.pi / 2 - _STAR)
        f = 1.3 * u**3 * (4.0 - 3.0 * u)
    return f if a_c < math.pi / 2 else -f


def test_multiplier_matches_the_architect_table() -> None:
    alpha = np.radians(_TABLE_DEG)
    np.testing.assert_allclose(axial_multiplier(alpha), _TABLE_F, rtol=1e-5, atol=1e-6)


def test_multiplier_matches_the_formula_oracle_on_a_fine_grid() -> None:
    alpha = np.linspace(0.0, math.pi, 721)
    expected = np.array([_oracle(a) for a in alpha])
    np.testing.assert_allclose(axial_multiplier(alpha), expected, rtol=1e-13, atol=1e-15)


@pytest.mark.parametrize("deg", [0.0, 17.0, 90.0])
def test_slope_is_zero_at_the_joints(deg: float) -> None:
    # one-sided differences from both sides: with zero slope they are O(f'' h) ~ 1e-6, against
    # the O(1) a kinked joint would give
    h = 1e-7
    a = math.radians(deg)
    here = axial_multiplier(np.array([a]))[0]
    right = (axial_multiplier(np.array([a + h]))[0] - here) / h
    left = (here - axial_multiplier(np.array([a - h]))[0]) / h
    if deg > 0.0:
        assert abs(left) < 1e-4
    assert abs(right) < 1e-4


def test_multiplier_is_continuous_at_17_degrees() -> None:
    eps = 1e-9
    below = axial_multiplier(np.array([_STAR - eps]))[0]
    above = axial_multiplier(np.array([_STAR + eps]))[0]
    assert below == pytest.approx(1.3, abs=1e-8)
    assert above == pytest.approx(1.3, abs=1e-8)


def test_multiplier_is_antisymmetric_about_90_degrees() -> None:
    a = np.radians(np.linspace(0.0, 89.0, 30))
    np.testing.assert_allclose(axial_multiplier(math.pi - a), -axial_multiplier(a), atol=1e-15)


def test_multiplier_clamps_outside_zero_to_pi() -> None:
    out = axial_multiplier(np.array([-0.3, math.pi + 0.3]))
    np.testing.assert_allclose(out, [1.0, -1.0], atol=1e-15)


def test_multiplier_keeps_the_shape_of_a_2d_input() -> None:
    alpha = np.zeros((3, 2))
    assert axial_multiplier(alpha).shape == (3, 2)
