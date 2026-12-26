"""`models/aerodynamics/openrocket/axial.py` (AD-1, `architecture-alpha-drag.md` 5.1): OpenRocket's
empirical axial multiplier. L1, numpy only.

The zero-angle drag `C_D0(Ma)` becomes the body-axis axial coefficient `C_A = f(alpha) C_D0`
(thesis section 3.4.7; `BarrowmanDragCalculator` `getAxialDragMultiplier`). `f` rises from 1 at
`alpha = 0` to 1.3 at 17 degrees and falls to 0 at 90 degrees, with zero slope at all three points
(two cubic pieces); for `alpha > 90 deg` (tail first) it changes sign, so the axial force still
opposes the motion. It is a body-axis quantity: the wind-axis drag is `C_A cos(alpha) + C_N
sin(alpha)` and the normal force carries most of the rise with angle of attack.

OpenRocket builds the two pieces with a `PolyInterpolator` from end conditions; the closed forms
below satisfy the same conditions (value 1, slope 0 at 0; value 1.3, slope 0 at 17 degrees;
value 0, slope 0, curvature 0 at 90 degrees), so they are the same polynomials.
"""

# Implements: eq:aero:axial-multiplier

from __future__ import annotations

import math

import numpy as np

#: The angle (rad) of the peak of the multiplier, 17 degrees.
PEAK_ANGLE = math.radians(17.0)
#: The value of the multiplier at the peak.
PEAK_VALUE = 1.3


def axial_multiplier(alpha_t: np.ndarray) -> np.ndarray:
    """Signed `f(alpha_t)` (see the module docstring), `alpha_t` in radians, clamped to
    `[0, pi]` as OpenRocket does; the result has the shape of `alpha_t`."""
    alpha = np.clip(np.asarray(alpha_t, dtype=float), 0.0, math.pi)
    folded = np.where(alpha <= math.pi / 2.0, alpha, math.pi - alpha)
    rising = folded < PEAK_ANGLE
    t = folded / PEAK_ANGLE
    u = (math.pi / 2.0 - folded) / (math.pi / 2.0 - PEAK_ANGLE)
    magnitude = np.where(
        rising,
        1.0 + (PEAK_VALUE - 1.0) * t**2 * (3.0 - 2.0 * t),
        PEAK_VALUE * u**3 * (4.0 - 3.0 * u),
    )
    return np.where(alpha < math.pi / 2.0, magnitude, -magnitude)


def axial_multiplier_float(alpha_t: float) -> float:
    """`axial_multiplier` on one Python float (the fast planar step calls it per stage; plain
    `math` costs a fiftieth of the array version). Same formulas, same result."""
    alpha = min(max(alpha_t, 0.0), math.pi)
    folded = alpha if alpha <= math.pi / 2.0 else math.pi - alpha
    if folded < PEAK_ANGLE:
        t = folded / PEAK_ANGLE
        magnitude = 1.0 + (PEAK_VALUE - 1.0) * t**2 * (3.0 - 2.0 * t)
    else:
        u = (math.pi / 2.0 - folded) / (math.pi / 2.0 - PEAK_ANGLE)
        magnitude = PEAK_VALUE * u**3 * (4.0 - 3.0 * u)
    return magnitude if alpha < math.pi / 2.0 else -magnitude
