"""`models/aerodynamics/openrocket/stagnation.py` (RP-022, OpenRocket-aerodynamics stage, §7.3):
`stagnation_pressure_ratio`/`stagnation_cd`, (B.1)/(B.2) of `openrocket-aero-proposal.md`'s thesis
numbering.

Hand-computed values at `Ma=0.5` (subsonic branch) and `Ma=2.0` (supersonic branch), plus a
continuity check at `Ma=1.0`: the two formula branches do not exactly agree there (OpenRocket's
own source has this same small kink -- `dev/docs/stoney-c3-research-notes.md` §1's quoted
`calculateStagnationCD`), so this is a "small and expected" check, not an equality assertion.
"""

from __future__ import annotations

import numpy as np
import pytest

from rocket_physics.models.aerodynamics.openrocket.stagnation import (
    stagnation_cd,
    stagnation_pressure_ratio,
)

# -- stagnation_pressure_ratio ------------------------------------------------------------------


def test_subsonic_ratio_matches_a_hand_computed_value_at_mach_0_5() -> None:
    # q_stag/q = 1 + Ma**2/4 + Ma**4/40, standalone calculation: 1 + 0.0625 + 0.0015625.
    result = stagnation_pressure_ratio(np.array([0.5]))
    assert result[0] == pytest.approx(1.0640625, rel=1e-12)


def test_supersonic_ratio_matches_a_hand_computed_value_at_mach_2_0() -> None:
    # q_stag/q = 1.84 - 0.76/4 + 0.166/16 + 0.035/64, standalone calculation.
    result = stagnation_pressure_ratio(np.array([2.0]))
    assert result[0] == pytest.approx(1.660921875, rel=1e-12)


def test_ratio_at_mach_zero_is_exactly_one() -> None:
    result = stagnation_pressure_ratio(np.array([0.0]))
    assert result[0] == pytest.approx(1.0, abs=1e-12)


def test_ratio_does_not_raise_a_runtime_warning_for_a_mixed_subsonic_supersonic_batch() -> None:
    # Regression: np.where evaluates both branches eagerly -- a batch containing Ma=0.0 must not
    # trigger a division-by-zero warning from the (discarded) supersonic branch.
    with np.errstate(all="raise"):
        result = stagnation_pressure_ratio(np.array([0.0, 0.5, 1.0, 1.5, 2.0]))
    assert np.all(np.isfinite(result))


# -- stagnation_cd --------------------------------------------------------------------------------


def test_stagnation_cd_matches_a_hand_computed_value_at_mach_0_5() -> None:
    result = stagnation_cd(np.array([0.5]))
    assert result[0] == pytest.approx(0.85 * 1.0640625, rel=1e-12)


def test_stagnation_cd_matches_a_hand_computed_value_at_mach_2_0() -> None:
    result = stagnation_cd(np.array([2.0]))
    assert result[0] == pytest.approx(0.85 * 1.660921875, rel=1e-12)


def test_stagnation_cd_is_always_positive_over_a_wide_mach_range() -> None:
    # C_0 is used as a denominator inside (B.9) elsewhere in this stage -- it must never be 0 or
    # negative for any real Mach number.
    mach = np.linspace(0.0, 5.0, 200)
    result = stagnation_cd(mach)
    assert np.all(result > 0.0)


# -- continuity at Ma=1.0 -------------------------------------------------------------------------


def test_the_two_branches_disagree_only_slightly_at_mach_one() -> None:
    # Hand-computed: sub(1) = 1 + 1/4 + 1/40 = 1.275; sup(1) = 1.84 - 0.76 + 0.166 + 0.035 = 1.281.
    # A real, small discontinuity (~0.0051 in C_D terms) inherent to the source formula -- not a
    # bug, and not something a smoothing pass should silently paper over (same "kink is real and
    # expected" framing `friction.py`'s own Ma=1 switch uses).
    just_below = stagnation_cd(np.array([0.999999999]))[0]
    just_above = stagnation_cd(np.array([1.000000001]))[0]
    assert abs(just_above - just_below) < 0.01
    assert abs(just_above - just_below) > 1e-6  # the jump is real, not a numerical artifact
