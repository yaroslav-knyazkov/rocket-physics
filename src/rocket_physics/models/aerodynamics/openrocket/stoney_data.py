"""`models/aerodynamics/openrocket/stoney_data.py` (RP-022, OpenRocket-aerodynamics stage, §7.3):
the nine Stoney `C_3` nose-cone pressure-drag tables, transcribed **verbatim** (every literal, no
rounding, no dropped trailing zeros) from OpenRocket's own `SymmetricComponentCalc.java`
(`dev/docs/stoney-c3-research-notes.md` §1, quoted from a `javatips.net` mirror of an older
`net.sf.openrocket` checkout, corroborated -- but not byte-verified against current
`info.openrocket.core` HEAD -- against GitHub issue #3530; see that research-notes file's "Risks
/ unresolved" section).

Underlying data: Stoney, W., "Collection of Zero-Lift Drag Data on Bodies of Revolution from
Free-Flight Investigations", NASA TR-R-100, NTRS 19630004995, p.16 -- measured at a fixed nose
fineness ratio of 3; `nose_wave.py`'s (B.9) extrapolates each table to any other fineness ratio.

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1**, same as
`stagnation.py`/`shapes.py`/`flow.py`/`friction.py`. It imports only `numpy` -- no project module,
up or down.

**Purity (architecture §7.3 / §12's "Purity" row):** every table below is a module-level `tuple`
constant, not a data file read at import time -- `tools/layers.py`'s module-purity rule has
nothing to flag here, and provenance stays next to the numbers instead of living in a separate
asset nobody reads.

`c3_at`'s two boundary rules (ticket RP-022, architecture §7.3):

- **Below the table's first Mach point, return exactly `0`** -- not a flat extrapolation of the
  first value. Seven of these nine tables already have a *literal* first value of `0.0` (the
  "degenerate `C_3(Ma_first) = 0`" case architecture §7.3 calls out); `ellipsoid` (0.110) and
  `x14` (0.140) do not, and this rule still applies to them -- it is a uniform policy for "there
  is no data here", independent of what each table's own first literal value happens to be. This
  matters because (B.9) in `nose_wave.py` divides by `C_0`: a `C_3` of exactly `0` makes `(C_3 /
  C_0) ** log4(f_N + 1)` collapse to `0` (for any `f_N > 0`) instead of raising or extrapolating
  into territory Stoney never measured.
- **Above the table's last Mach point, hold the last value** (flat extrapolation) -- matches
  OpenRocket's own `LinearInterpolator` semantics; the `ellipsoid` table's own trailing comment in
  the Java source, `/* constant */`, says so explicitly for that one table, and the same behaviour
  is assumed for the other eight (research-notes §1, "implied by `LinearInterpolator` semantics").
"""

from __future__ import annotations

import numpy as np

# Each table is (mach_points, c3_points) -- both tuples, same length, mach_points strictly
# increasing. C_3 is the measured pressure-drag coefficient of that nose shape at fineness ratio
# 3, at that Mach number.

ELLIPSOID_C3 = (
    (1.2, 1.25, 1.3, 1.4, 1.6, 2.0, 2.4),
    (0.110, 0.128, 0.140, 0.148, 0.152, 0.159, 0.162),  # flat-extrapolated above 2.4 ("constant")
)

X14_C3 = (  # power, n = 0.25
    (1.2, 1.3, 1.4, 1.6, 1.8, 2.2, 2.6, 3.0, 3.6),
    (0.140, 0.156, 0.169, 0.192, 0.206, 0.227, 0.241, 0.249, 0.252),
)

X12_C3 = (  # power, n = 0.5
    (0.925, 0.95, 1.0, 1.05, 1.1, 1.2, 1.3, 1.7, 2.0),
    (0, 0.014, 0.050, 0.060, 0.059, 0.081, 0.084, 0.085, 0.078),
)

X34_C3 = (  # power, n = 0.75
    (0.8, 0.9, 1.0, 1.06, 1.2, 1.4, 1.6, 2.0, 2.8, 3.4),
    (0, 0.015, 0.078, 0.121, 0.110, 0.098, 0.090, 0.084, 0.078, 0.074),
)

VON_KARMAN_C3 = (  # haack, C = 0 (LD-Haack / von Karman, minimum drag)
    (0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0, 3.0),
    (0, 0.010, 0.027, 0.055, 0.070, 0.081, 0.095, 0.097, 0.091, 0.083),
)

LV_HAACK_C3 = (  # haack, C = 1/3 (L-V Haack)
    (0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.6, 2.0),
    (0, 0.010, 0.024, 0.066, 0.084, 0.100, 0.114, 0.117, 0.113),
)

PARABOLIC_FULL_C3 = (  # parabolic, k = 1 (full parabolic)
    (0.95, 0.975, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7),
    (0, 0.016, 0.041, 0.092, 0.109, 0.119, 0.113, 0.108),
)

PARABOLIC_12_C3 = (  # parabolic, k = 0.5
    (0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.3, 1.5, 1.8),
    (0, 0.016, 0.042, 0.100, 0.126, 0.125, 0.100, 0.090, 0.088),
)

PARABOLIC_34_C3 = (  # parabolic, k = 0.75
    (0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7),
    (0, 0.023, 0.073, 0.098, 0.107, 0.106, 0.089, 0.082),
)


def c3_at(table: tuple[tuple[float, ...], tuple[float, ...]], mach: np.ndarray) -> np.ndarray:
    """`C_3` (measured, fineness-ratio-3 pressure drag) at `mach`, vectorized, piecewise-linear
    within `table`'s own Mach range, `0` below its first point, flat-extrapolated above its last
    point (module docstring).

    `table` is one of the nine module-level constants above (or any `(mach_points, c3_points)`
    pair shaped the same way) -- this function does no shape-to-table mapping; that is
    `nose_wave.py`'s job, one layer up.
    """
    mach_points, c3_points = table
    mach_a = np.asarray(mach, dtype=float)

    # np.interp already flat-extrapolates on BOTH sides by default (clamping to the first/last
    # y-value) -- exactly the "above the last point" rule, but the WRONG rule below the first
    # point (module docstring: below-first must be 0, not the first table value).
    interpolated = np.interp(mach_a, mach_points, c3_points)
    return np.where(mach_a < mach_points[0], 0.0, interpolated)
