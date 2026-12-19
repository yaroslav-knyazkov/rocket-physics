"""`models/aerodynamics/openrocket/stagnation.py` (RP-022, OpenRocket-aerodynamics stage, §7.3):
the blunt-cylinder stagnation-pressure curve (B.1)/(B.2) of `openrocket-aero-proposal.md`'s thesis
numbering -- a direct, faithful transcription of OpenRocket's own
`BarrowmanCalculator.calculateStagnationCD` (quoted verbatim in
`dev/docs/stoney-c3-research-notes.md` §1).

This is `C_0` in the fineness-ratio extrapolation (B.9) every Stoney-table-driven nose shape uses
(`stoney_data.py`/`nose_wave.py`), and, separately, the universal `f_N -> 0` (blunt-cylinder)
limit every nose shape -- including `conical` -- reduces to as the fineness ratio goes to zero.
It is also the leading-edge/launch-lug reference curve used by later tickets in this stage (fin
pressure drag, (3.90)).

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1**, same as
`shapes.py`/`flow.py`/`friction.py`. It imports nothing from this project -- `numpy` only -- so it
cannot violate the layer ladder in either direction.
"""

# Implements: eq:aero:stagnation-cd

from __future__ import annotations

import numpy as np


def stagnation_pressure_ratio(mach: np.ndarray) -> np.ndarray:
    """`q_stag/q`, (B.1), vectorized over `mach`:

    `1 + Ma**2/4 + Ma**4/40` for `Ma <= 1`;
    `1.84 - 0.76/Ma**2 + 0.166/Ma**4 + 0.035/Ma**6` for `Ma > 1`.

    `np.where` evaluates both branches eagerly, so the `Ma > 1` branch's `1/Ma**2` etc. would see
    `Ma = 0` for real (a perfectly ordinary input) and raise a `RuntimeWarning` even though that
    branch is discarded for every subsonic element -- the same "clip before dividing" pattern
    `friction.py`'s `skin_friction_coefficient` already uses for its own `np.where` branches.
    """
    mach_a = np.asarray(mach, dtype=float)
    subsonic = mach_a <= 1.0

    subsonic_ratio = 1.0 + mach_a**2 / 4.0 + mach_a**4 / 40.0

    # Clip the denominator away from 0 before computing the discarded-for-subsonic-elements
    # supersonic branch -- the clipped value is never selected by the outer np.where once
    # mach_a <= 1.0 (1.0 itself is a legal, finite input to this branch's own formula too).
    safe_mach = np.where(subsonic, 1.0, mach_a)
    supersonic_ratio = 1.84 - 0.76 / safe_mach**2 + 0.166 / safe_mach**4 + 0.035 / safe_mach**6

    return np.where(subsonic, subsonic_ratio, supersonic_ratio)


def stagnation_cd(mach: np.ndarray) -> np.ndarray:
    """`C_D,stag = 0.85 * (q_stag/q)`, (B.2). This is `C_0` in (B.9) -- the universal
    fineness-ratio-0 baseline every Stoney-table nose shape's (B.9) route extrapolates away from.
    (`conical`/`ogive` do not use this function at all -- they have their own closed-form `Ma = 1`
    boundary value, `nose_wave.py`'s (B.6).)"""
    return 0.85 * stagnation_pressure_ratio(mach)
