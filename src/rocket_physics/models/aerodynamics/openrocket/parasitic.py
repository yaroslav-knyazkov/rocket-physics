"""`models/aerodynamics/openrocket/parasitic.py` (RP-026, OpenRocket-aerodynamics stage, §7.7):
parasitic drag of launch lugs and rail buttons -- (3.95)/(3.96) of `openrocket-aero-proposal.md`'s
thesis numbering (§2.6).

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1.** It imports
`rocket_physics.config.geometry` downward (L0), and `stagnation.py` **sideways** (L1, same
package, RP-022) for `C_D,stag` -- never anything upward.

(3.95) `C_D,parasitic(Ma) = max(1.3 - 0.3*l/d, 1) * C_D,stag(Ma)`, (3.96) `A_parasitic =
pi*r_ext**2 - pi*r_int**2 * max(1 - l/d, 0)`, where `l = lug.length`, `d = lug.outer_diameter`
(the lug's own outer diameter -- *not* the body tube it is mounted on), `r_ext =
lug.outer_diameter/2`, `r_int = lug.inner_diameter/2` (RP-017's `LaunchLug.inner_diameter`
defaults to `0.0`, "a solid pin/button" per its own field docstring).

`A_parasitic` interpolates between two reference-area readings via `l/d`:

- `l = 0` (a wire loop, per the thesis's own description: "the inside of the tube is not
  frontal area") -- `max(1 - l/d, 0) = 1`, so the *full* inner-hole area is subtracted, giving
  the smaller wire-loop frontal area (outer disk minus inner hole, the full annulus).
- `l > d` (`l/d > 1`, "a solid cylinder, it is") -- `max(1 - l/d, 0) = 0`, so the inner-hole term
  vanishes *regardless of `r_int`*, and `A_parasitic` reduces to the full outer disk
  `pi*r_ext**2`. The inner hole does **not** get subtracted once the lug is "long enough" --
  this is the mechanism that interpolates between the two readings, not a special case.
- `inner_diameter = 0.0` (the default, "solid pin/button") makes the second term of (3.96)
  vanish identically for *any* `l/d`, since `r_int = 0` -- `A_parasitic` reduces to the plain
  disk `pi*r_ext**2`, the "solid cylinder" reference area OpenRocket/the thesis describe for a
  rail button.

**Deliberate divergence from the project's own MATLAB reference (documented, expected -- do
NOT "fix" this toward the MATLAB):** the MATLAB drops the `max{1.3-0.3*l/d, 1}` multiplier of
(3.95) entirely, and substitutes a hand-computed `S_LL = n*d*h` for (3.96)
(`openrocket-aero-proposal.md` §6.5). This module implements the **thesis** equations
(3.95)/(3.96) as stated, not the MATLAB's simplification -- architecture §7.7/§12.3 item 4
records the resulting ~1.8% cross-check delta against the MATLAB on this one term as a known,
explained difference, not a bug.
"""

# Implements: eq:aero:parasitic

from __future__ import annotations

import math

import numpy as np

from rocket_physics.config.geometry import LaunchLug
from rocket_physics.models.aerodynamics.openrocket.stagnation import stagnation_cd


def parasitic_cd(lug: LaunchLug, mach: np.ndarray, *, reference_area: float) -> np.ndarray:
    """(3.95)/(3.96), times `lug.count`, rescaled to `reference_area` (`geometry.reference_area`).

    `C_D,parasitic(Ma) = max(1.3 - 0.3*l/d, 1) * stagnation_cd(Ma)`, `A_parasitic = pi*r_ext**2 -
    pi*r_int**2 * max(1 - l/d, 0)`; the returned array is
    `C_D,parasitic(Ma) * A_parasitic * lug.count / reference_area`.
    """
    mach_a = np.asarray(mach, dtype=float)
    length = lug.length
    outer_diameter = lug.outer_diameter
    r_ext = outer_diameter / 2.0
    r_int = lug.inner_diameter / 2.0
    length_over_diameter = length / outer_diameter

    multiplier = max(1.3 - 0.3 * length_over_diameter, 1.0)
    area = math.pi * r_ext**2 - math.pi * r_int**2 * max(1.0 - length_over_diameter, 0.0)

    return multiplier * stagnation_cd(mach_a) * area * lug.count / reference_area
