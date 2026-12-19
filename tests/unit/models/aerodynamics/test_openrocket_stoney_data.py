"""`models/aerodynamics/openrocket/stoney_data.py` (RP-022, OpenRocket-aerodynamics stage, §7.3):
the nine Stoney `C_3` tables (verbatim literals) and `c3_at`'s piecewise-linear lookup with its
two boundary rules (below-first-point-is-zero, above-last-point-is-flat).

Spot-check tests compare against the literals in the ticket/`stoney-c3-research-notes.md` §1
directly -- not derived from the implementation -- so an accidental edit to a table (a transposed
digit, a dropped trailing zero) is caught even though the table is "obviously" correct-looking
module data.
"""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.models.aerodynamics.openrocket.stoney_data import (
    ELLIPSOID_C3,
    LV_HAACK_C3,
    PARABOLIC_12_C3,
    PARABOLIC_34_C3,
    PARABOLIC_FULL_C3,
    VON_KARMAN_C3,
    X12_C3,
    X14_C3,
    X34_C3,
    c3_at,
)

# -- spot-checks: every table, a few literal points each ----------------------------------------


def test_ellipsoid_table_spot_checks() -> None:
    mach_points, c3_points = ELLIPSOID_C3
    assert mach_points[0] == 1.2
    assert mach_points[-1] == 2.4
    assert c3_points[0] == 0.110
    assert c3_points[2] == 0.140  # Ma=1.3
    assert c3_points[-1] == 0.162


def test_x14_table_spot_checks() -> None:
    mach_points, c3_points = X14_C3
    assert mach_points == (1.2, 1.3, 1.4, 1.6, 1.8, 2.2, 2.6, 3.0, 3.6)
    assert c3_points == (0.140, 0.156, 0.169, 0.192, 0.206, 0.227, 0.241, 0.249, 0.252)


def test_x12_table_spot_checks() -> None:
    mach_points, c3_points = X12_C3
    assert mach_points[0] == 0.925
    assert c3_points[0] == 0
    assert mach_points[6] == 1.3
    assert c3_points[6] == 0.084
    assert c3_points[-1] == 0.078


def test_x34_table_spot_checks() -> None:
    mach_points, c3_points = X34_C3
    assert mach_points == (0.8, 0.9, 1.0, 1.06, 1.2, 1.4, 1.6, 2.0, 2.8, 3.4)
    assert c3_points == (0, 0.015, 0.078, 0.121, 0.110, 0.098, 0.090, 0.084, 0.078, 0.074)


def test_von_karman_table_spot_checks() -> None:
    mach_points, c3_points = VON_KARMAN_C3
    assert mach_points[0] == 0.9
    assert c3_points[0] == 0
    assert mach_points[2] == 1.0
    assert c3_points[2] == 0.027
    assert c3_points[-1] == 0.083


def test_lv_haack_table_spot_checks() -> None:
    mach_points, c3_points = LV_HAACK_C3
    assert mach_points == (0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0)
    assert c3_points == (0, 0.010, 0.024, 0.066, 0.084, 0.100, 0.114, 0.117, 0.113)


def test_parabolic_full_table_spot_checks() -> None:
    mach_points, c3_points = PARABOLIC_FULL_C3
    assert mach_points == (0.95, 0.975, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7)
    assert c3_points == (0, 0.016, 0.041, 0.092, 0.109, 0.119, 0.113, 0.108)


def test_parabolic_12_table_spot_checks() -> None:
    mach_points, c3_points = PARABOLIC_12_C3
    assert mach_points == (0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.3, 1.5, 1.8)
    assert c3_points == (0, 0.016, 0.042, 0.100, 0.126, 0.125, 0.100, 0.090, 0.088)


def test_parabolic_34_table_spot_checks() -> None:
    mach_points, c3_points = PARABOLIC_34_C3
    assert mach_points == (0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7)
    assert c3_points == (0, 0.023, 0.073, 0.098, 0.107, 0.106, 0.089, 0.082)


# -- c3_at: below-first-point-is-zero ------------------------------------------------------------


def test_c3_at_returns_zero_strictly_below_the_first_mach_point() -> None:
    # VON_KARMAN_C3 starts at Ma=0.9 -- Ma=0.5 is well below it.
    result = c3_at(VON_KARMAN_C3, np.array([0.5]))
    assert result[0] == pytest.approx(0.0)


def test_c3_at_returns_zero_below_the_first_point_even_for_a_table_with_a_nonzero_first_value() -> (
    None
):
    # ELLIPSOID_C3's own literal first value is 0.110, not 0 -- the below-first-point rule is
    # "there is no data here", not "flat-extrapolate the first value", regardless of what that
    # first value happens to be.
    result = c3_at(ELLIPSOID_C3, np.array([1.0]))  # ELLIPSOID_C3 starts at Ma=1.2
    assert result[0] == pytest.approx(0.0)


def test_c3_at_matches_the_tables_own_first_value_exactly_at_the_first_point() -> None:
    result = c3_at(X14_C3, np.array([1.2]))
    assert result[0] == pytest.approx(0.140)


# -- c3_at: above-last-point-is-flat --------------------------------------------------------------


def test_c3_at_holds_the_last_value_above_the_last_mach_point() -> None:
    # ELLIPSOID_C3's own Java comment literally says "/* constant */" past Ma=2.4.
    result = c3_at(ELLIPSOID_C3, np.array([5.0]))
    assert result[0] == pytest.approx(0.162)


def test_c3_at_matches_the_tables_own_last_value_exactly_at_the_last_point() -> None:
    result = c3_at(PARABOLIC_FULL_C3, np.array([1.7]))
    assert result[0] == pytest.approx(0.108)


# -- c3_at: interior linear interpolation ---------------------------------------------------------


def test_c3_at_interpolates_linearly_between_two_table_points() -> None:
    # X34_C3 has consecutive points (1.0, 0.078) and (1.06, 0.121) -- hand-computed midpoint.
    mach_mid = 1.03
    expected = 0.078 + (0.121 - 0.078) * (mach_mid - 1.0) / (1.06 - 1.0)
    result = c3_at(X34_C3, np.array([mach_mid]))
    assert result[0] == pytest.approx(expected, rel=1e-12)


def test_c3_at_is_vectorized_over_a_mixed_batch() -> None:
    # One element below the first point, one interior, one above the last point, in one call.
    mach = np.array([0.1, 1.0, 10.0])
    result = c3_at(X12_C3, mach)
    assert result[0] == pytest.approx(0.0)
    assert result[1] == pytest.approx(0.050)
    assert result[2] == pytest.approx(0.078)
