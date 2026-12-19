"""`models/aerodynamics/openrocket/parasitic.py` (RP-026, OpenRocket-aerodynamics stage, §7.7):
`parasitic_cd` -- (3.95)/(3.96) of `openrocket-aero-proposal.md`'s thesis numbering (§2.6).

Hand-computed values are derived from the thesis equations directly (`math.pi` arithmetic
written in each test, independent of the module under test), with `C_D,stag` sourced from a
real `stagnation_cd(mach)` call -- never a hardcoded multiplier constant.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from rocket_physics.config.geometry import LaunchLug
from rocket_physics.models.aerodynamics.openrocket.parasitic import parasitic_cd
from rocket_physics.models.aerodynamics.openrocket.stagnation import stagnation_cd

# -- a specific hand-computed value (not on any edge case) ----------------------------------


def test_parasitic_cd_matches_a_hand_computed_value() -> None:
    # l/d = 0.01/0.02 = 0.5 -- neither the wire-loop (l=0) nor the solid-cylinder (l>d) edge.
    lug = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.012, length=0.01)
    mach = np.array([0.5])
    reference_area = 0.0314159265  # arbitrary S_ref, not a "clean" number by construction.

    r_ext = 0.01
    r_int = 0.006
    # (3.95): max(1.3 - 0.3*0.5, 1) = max(1.15, 1) = 1.15.
    multiplier = 1.15
    # (3.96): pi*0.01**2 - pi*0.006**2*max(1-0.5, 0) = pi*0.0001 - pi*0.000036*0.5
    #       = pi*(0.0001 - 0.000018) = pi*0.000082.
    area = math.pi * r_ext**2 - math.pi * r_int**2 * 0.5
    assert area == pytest.approx(math.pi * 0.000082, rel=1e-12)
    cd_stag = stagnation_cd(mach)[0]
    expected = multiplier * cd_stag * area * lug.count / reference_area

    result = parasitic_cd(lug, mach, reference_area=reference_area)
    assert result[0] == pytest.approx(expected, rel=1e-12)


# -- inner_diameter=0.0 (default): "a solid pin/button" ---------------------------------------


def test_zero_inner_diameter_reduces_area_to_a_plain_disk_regardless_of_l_over_d() -> None:
    # inner_diameter defaults to 0.0 -- r_int=0 makes (3.96)'s second term vanish identically,
    # for any l/d (here l/d = 0.3, deliberately not 0 and not >1, to show the vanishing is from
    # r_int=0 alone, not from either max() branch landing on its own zero/one boundary).
    lug = LaunchLug(count=1, outer_diameter=0.02, length=0.006)
    mach = np.array([0.5])
    reference_area = 0.0314159265

    r_ext = 0.01
    expected_area = math.pi * r_ext**2  # the plain disk, no annulus subtracted at all.
    multiplier = 1.3 - 0.3 * (0.006 / 0.02)  # 1.21, not floored.
    cd_stag = stagnation_cd(mach)[0]
    expected = multiplier * cd_stag * expected_area * lug.count / reference_area

    result = parasitic_cd(lug, mach, reference_area=reference_area)
    assert result[0] == pytest.approx(expected, rel=1e-12)


# -- l=0.0: "a wire loop... the inside of the tube is not frontal area" -----------------------


def test_zero_length_subtracts_the_full_inner_hole_the_wire_loop_case() -> None:
    # l=0 -> max(1 - 0/d, 0) = 1, so the full annulus (outer disk minus inner hole) is the
    # frontal area -- smaller than the solid-cylinder reading, exactly the thesis's "wire loop"
    # description.
    lug = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.01, length=1e-9)
    mach = np.array([0.5])
    reference_area = 0.0314159265

    r_ext = 0.01
    r_int = 0.005
    expected_area = math.pi * r_ext**2 - math.pi * r_int**2  # full annulus subtracted.
    # multiplier at l/d ~ 0 is max(1.3 - ~0, 1) = 1.3.
    multiplier = 1.3
    cd_stag = stagnation_cd(mach)[0]
    expected = multiplier * cd_stag * expected_area * lug.count / reference_area

    result = parasitic_cd(lug, mach, reference_area=reference_area)
    assert result[0] == pytest.approx(expected, rel=1e-6)


# -- l > d: "a solid cylinder, it is" ----------------------------------------------------------


def test_length_greater_than_diameter_reduces_area_to_the_full_outer_disk() -> None:
    # l/d = 0.03/0.02 = 1.5 > 1 -> max(1 - 1.5, 0) = 0, so the inner-hole term vanishes
    # regardless of inner_diameter being nonzero -- the hole is NOT subtracted once the lug is
    # "long enough", unlike the l=0 case above where the same (nonzero) hole IS subtracted.
    lug = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.015, length=0.03)
    mach = np.array([0.5])
    reference_area = 0.0314159265

    r_ext = 0.01
    expected_area = math.pi * r_ext**2  # full outer disk, inner hole not subtracted.
    multiplier = 1.0  # 1.3 - 0.3*1.5 = 0.85, floored to 1.0 (see the dedicated floor test below).
    cd_stag = stagnation_cd(mach)[0]
    expected = multiplier * cd_stag * expected_area * lug.count / reference_area

    result = parasitic_cd(lug, mach, reference_area=reference_area)
    assert result[0] == pytest.approx(expected, rel=1e-12)


# -- max{1.3 - 0.3*l/d, 1} floor ----------------------------------------------------------------


def test_multiplier_is_not_floored_when_l_over_d_is_small() -> None:
    # l/d = 0.5 -> 1.3 - 0.15 = 1.15, strictly above the floor -- the un-floored formula value
    # must be used as-is.
    lug = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.01, length=0.01)
    mach = np.array([0.5])
    reference_area = 0.0314159265

    r_ext = 0.01
    r_int = 0.005
    area = math.pi * r_ext**2 - math.pi * r_int**2 * 0.5
    multiplier = 1.15
    cd_stag = stagnation_cd(mach)[0]
    expected = multiplier * cd_stag * area * lug.count / reference_area

    result = parasitic_cd(lug, mach, reference_area=reference_area)
    assert result[0] == pytest.approx(expected, rel=1e-12)


def test_multiplier_is_floored_to_one_when_l_over_d_is_large() -> None:
    # l/d = 2.0 -> 1.3 - 0.6 = 0.7, which is below the floor -- max{..., 1} must clamp this to
    # 1.0, not let it fall through to 0.7.
    lug = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.01, length=0.04)
    mach = np.array([0.5])
    reference_area = 0.0314159265

    r_ext = 0.01
    area = math.pi * r_ext**2  # l/d=2 > 1 -> second term of (3.96) also vanishes.
    multiplier = 1.0
    cd_stag = stagnation_cd(mach)[0]
    expected = multiplier * cd_stag * area * lug.count / reference_area

    result = parasitic_cd(lug, mach, reference_area=reference_area)
    assert result[0] == pytest.approx(expected, rel=1e-12)
    # And it must differ from the un-floored (wrong) 0.7*cd_stag*area/reference_area value.
    wrong = 0.7 * cd_stag * area * lug.count / reference_area
    assert result[0] != pytest.approx(wrong, rel=1e-6)


# -- lug.count multiplier ------------------------------------------------------------------------


def test_doubling_count_doubles_the_result() -> None:
    mach = np.array([0.3, 0.8, 1.5])
    reference_area = 0.05
    lug_one = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.01, length=0.01)
    lug_two = LaunchLug(count=2, outer_diameter=0.02, inner_diameter=0.01, length=0.01)

    result_one = parasitic_cd(lug_one, mach, reference_area=reference_area)
    result_two = parasitic_cd(lug_two, mach, reference_area=reference_area)

    assert result_two == pytest.approx(2.0 * result_one, rel=1e-12)


# -- reference_area rescale -----------------------------------------------------------------------


def test_doubling_reference_area_halves_the_result() -> None:
    mach = np.array([0.3, 0.8, 1.5])
    lug = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.01, length=0.01)

    result_a = parasitic_cd(lug, mach, reference_area=0.05)
    result_b = parasitic_cd(lug, mach, reference_area=0.1)

    assert result_b == pytest.approx(0.5 * result_a, rel=1e-12)


# -- vectorized Mach input ------------------------------------------------------------------------


def test_parasitic_cd_is_vectorized_over_a_mach_array() -> None:
    lug = LaunchLug(count=1, outer_diameter=0.02, inner_diameter=0.01, length=0.01)
    mach = np.array([0.0, 0.5, 1.0, 1.5, 2.0, 3.0])

    result = parasitic_cd(lug, mach, reference_area=0.05)

    assert result.shape == mach.shape
    assert np.all(np.isfinite(result))
