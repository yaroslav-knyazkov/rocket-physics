"""`models/aerodynamics/openrocket/fins_drag.py` (RP-024, OpenRocket-aerodynamics stage, §7.5):
fin pressure drag -- (3.89)-(3.93) of `openrocket-aero-proposal.md`'s thesis numbering.

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1.** It imports
`rocket_physics.config.geometry` downward (L0), and `stagnation.py`/`base.py` **sideways** (both
L1, same package, RP-022/RP-025) -- never anything upward.

Split into leading edge and trailing edge, exactly like the thesis's own §3.4.4 split:

- **Leading edge.** `rounded`/`airfoil` profiles share (3.89), the circular-cylinder-in-cross-flow
  curve (three Mach branches); `square` uses (3.90), `stagnation.py`'s `stagnation_cd` (RP-022,
  imported sideways) directly. (3.91)'s sweep correction, `* cos(Gamma_L)**2`, then applies to
  *every* profile alike -- `Gamma_L = atan(sweep_length/semispan)` (RP-017's
  `leading_edge_sweep_angle` derived-property *formula*), recomputed here from the passed `fins`
  argument rather than read off `geometry.leading_edge_sweep_angle`. Same reasoning for the fin
  frontal area below: both quantities are pure functions of `FinSet` alone, and `geometry` is
  consulted for `reference_area` only -- the same "the passed component is the single source of
  truth, geometry only supplies S_ref" convention `transitions.py`'s `transition_pressure_cd`
  established (it never reads `geometry.mid_transition`/`tail_transition`, only
  `geometry.reference_area`). Reading `geometry.fins`'s own copies instead would silently use a
  stale fin set whenever a caller passes a `fins` that differs from `geometry.fins` (code-review
  finding, RP-024).
- **Trailing edge** (3.92): `square -> C_D,base` (the full value), `rounded -> 0.5 * C_D,base`,
  `airfoil -> 0.0`. `C_D,base` is `base.py`'s `base_cd_component(mach)` (RP-025, imported
  sideways).

Profile mapping is total (architecture §7.5), matching the project's own MATLAB-derived
`switch finProfile` convention:

| `profile` | leading edge                     | trailing edge   |
|-----------|-----------------------------------|-----------------|
| `square`  | `C_D,stag` (3.90, `stagnation_cd`)| `C_D,base`      |
| `rounded` | `C_D,LE_rounded` (3.89)           | `0.5*C_D,base`  |
| `airfoil` | `C_D,LE_rounded` (3.89)           | `0.0`           |

Total (3.93): `C_D,pressure = C_D,LE + C_D,TE`, referenced to the fin frontal area `N*t*s`
(`fins.count*fins.thickness*fins.semispan`, RP-017's `fin_frontal_area` derived-property
*formula*, recomputed from `fins` -- see "Leading edge" above), then rescaled to `S_ref`
(`geometry.reference_area`, the one thing actually read off `geometry`).

**Fin thickness drag deliberately does NOT appear here.** It is already carried by (3.85)'s
`(1 + 2*t/c_bar)` factor inside `friction_cd` (RP-021/`friction.py`'s own comment: "the latter is
why fin thickness does not reappear as a separate pressure-drag term elsewhere in this stage").
Omitting it here is correct, not a missed term -- do not "fix" this by adding a thickness-based
term, it would double-count what `friction_cd` already carries.
"""

# Implements: eq:aero:fin-leading
# Implements: eq:aero:fin-pressure

from __future__ import annotations

import math

import numpy as np

from rocket_physics.config.geometry import FinSet, VehicleGeometry
from rocket_physics.models.aerodynamics.openrocket.base import base_cd_component
from rocket_physics.models.aerodynamics.openrocket.stagnation import stagnation_cd


def _rounded_leading_edge_cd_perp(mach: np.ndarray) -> np.ndarray:
    """(3.89): the circular-cylinder-in-cross-flow leading-edge coefficient, *before* (3.91)'s
    sweep correction. Three branches, vectorized over `mach`: `Ma < 0.9`, `0.9 <= Ma < 1.0`,
    `Ma >= 1.0`. The mid/high branches agree exactly at `Ma=1.0`; the low/mid branches disagree
    by a small, real amount at `Ma=0.9` (inherent to the source formula, same "kink is real and
    expected" framing `stagnation.py`'s own `Ma=1` kink carries)."""
    mach_a = np.asarray(mach, dtype=float)
    low = mach_a < 0.9
    mid = (mach_a >= 0.9) & (mach_a < 1.0)

    # np.where evaluates every branch eagerly, so each branch's own singularity/domain issue must
    # be clipped away for the elements where it is discarded -- the same "safe_*" pattern
    # stagnation.py/base.py already use for their own np.where branches.
    safe_low_base = np.where(mach_a >= 1.0, 1.0, 1.0 - mach_a**2)
    low_value = safe_low_base ** (-0.417) - 1.0

    mid_value = 1.0 - 1.785 * (mach_a - 0.9)

    safe_mach = np.where(mach_a == 0.0, 1.0, mach_a)
    high_value = 1.214 - 0.502 / safe_mach**2 + 0.1095 / safe_mach**4

    return np.where(low, low_value, np.where(mid, mid_value, high_value))


def fin_pressure_cd(fins: FinSet, geometry: VehicleGeometry, mach: np.ndarray) -> np.ndarray:
    """(3.89)-(3.93). Referenced to the fin frontal area `N*t*s` (recomputed from `fins`), then
    rescaled to `S_ref` (`geometry.reference_area`). Vectorized over `mach`.

    `fins` is taken separately from `geometry` (rather than always reading `geometry.fins`) --
    the same pure-function-of-its-own-arguments convention `transitions.py`'s
    `transition_pressure_cd` uses for its own `transition` argument. `geometry` is consulted for
    `reference_area` only: the sweep angle and fin frontal area are both pure functions of
    `FinSet` alone, so they are computed from `fins` directly below, never from
    `geometry.fins` -- reading them off `geometry` instead would silently use a stale fin set
    whenever `fins is not geometry.fins` (module docstring; code-review finding, RP-024).
    """
    mach_a = np.asarray(mach, dtype=float)

    if fins.profile == "square":
        leading_edge_perp = stagnation_cd(mach_a)  # (3.90)
        trailing_edge = base_cd_component(mach_a)
    elif fins.profile == "rounded":
        leading_edge_perp = _rounded_leading_edge_cd_perp(mach_a)  # (3.89)
        trailing_edge = 0.5 * base_cd_component(mach_a)
    else:
        assert fins.profile == "airfoil"
        leading_edge_perp = _rounded_leading_edge_cd_perp(mach_a)  # (3.89)
        trailing_edge = np.zeros_like(mach_a)

    # (3.91): sweep correction, applies to every profile alike. Gamma_L recomputed from `fins`
    # (RP-017's leading_edge_sweep_angle formula) -- not read off geometry.leading_edge_sweep_angle.
    sweep_angle = math.atan(fins.sweep_length / fins.semispan)
    leading_edge = leading_edge_perp * math.cos(sweep_angle) ** 2

    # (3.93): total, referenced to the fin frontal area (RP-017's fin_frontal_area formula,
    # recomputed from `fins`), then rescaled to S_ref (the one value actually read off geometry).
    fin_frontal_area = fins.count * fins.thickness * fins.semispan
    cd_frontal = leading_edge + trailing_edge
    return cd_frontal * fin_frontal_area / geometry.reference_area
