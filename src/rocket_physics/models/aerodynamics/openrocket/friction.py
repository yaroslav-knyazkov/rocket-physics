"""`models/aerodynamics/openrocket/friction.py` (RP-021, OpenRocket-aerodynamics stage, §7.2):
skin friction, `openrocket-aero-proposal.md` §2.1 -- (3.78)-(3.81) base coefficient by Reynolds
regime, (3.82)-(3.84) compressibility correction, (3.85) conversion to `S_ref`.

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1**, same as
`flow.py`/`shapes.py` (RP-018/RP-020). It imports `rocket_physics.config.geometry.VehicleGeometry`
downward (L0 -> this is fine) and `rocket_physics.models.aerodynamics.openrocket.flow
.FlowReference` sideways (both L1, same package) -- never anything that would create an upward
import.

Three decisions the thesis/MATLAB leave open, resolved here (architecture §7.2):

1. **No transonic blend.** The MATLAB's `ormach_blend` linearly blends the subsonic (3.82) and
   supersonic (3.83)/(3.84) corrections over `0.9 <= Ma <= 1.1`; the thesis switches cleanly at
   `Ma = 1`. This module follows the thesis -- a hard switch (`mach <= 1.0` is subsonic,
   `mach > 1.0` is supersonic), no smoothing. The resulting kink at `Ma = 1` is real and expected.
2. **Roughness-limited floor rule.** After the roughness-compressibility correction (3.84), the
   corrected roughness-limited value is NOT used if it would fall below the corresponding
   turbulent-regime value: `C_fc = max(roughness_limited, turbulent)` whenever the roughness
   regime is selected (text immediately after (3.84) in the thesis).
3. **`R_crit` evaluated once, compared per Mach.** `R_crit` (3.79) depends only on `R_s / L`
   (surface roughness over reference length), not on Mach or Reynolds -- computed once per call,
   then compared against the per-Mach Reynolds number to pick the regime.

`skin_friction_coefficient` is referenced to the thesis's own wetted-area definition (3.77), NOT
`S_ref` -- `friction_cd` is the only place that applies the (3.85) rescale. `friction_cd` is
therefore the one drag term in this stage whose area conversion is baked into its own governing
equation rather than a separate area-ratio multiply tacked on afterward (architecture §7.1): its
return value is already at `S_ref` by construction.
"""

# Implements: eq:aero:skin-friction
# Implements: eq:aero:skin-friction-mach
# Implements: eq:aero:skin-friction-area

from __future__ import annotations

import math

import numpy as np

from rocket_physics.config.geometry import VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.flow import FlowReference

# Relative tolerance for friction_cd's own length-scale cross-check (flow.reference_length vs
# geometry.total_length) -- representation slop only (both ultimately come from the same
# geometry.total_length call in the normal construction path), same "tight on purpose" reasoning
# as config/geometry.py's GEOMETRY_CONTINUITY_RTOL, not a physics claim.
_LENGTH_CONSISTENCY_RTOL = 1e-9


def skin_friction_coefficient(
    reynolds: np.ndarray, mach: np.ndarray, roughness: float, length: float
) -> np.ndarray:
    """Base friction coefficient `C_fc`, vectorized over `reynolds`/`mach` (same shape, one
    Reynolds number per Mach number -- the caller's `FlowReference.reynolds(mach)`).

    **Referenced to the thesis's own wetted area (3.77), NOT `S_ref`** -- `friction_cd` below
    applies the (3.85) rescale; this function's return value must not be used as a drag
    coefficient on its own.

    `roughness` is `R_s` (metres) and `length` is the thesis's `L`/`Lt` reference length -- the
    same length scale `reynolds` was computed against, so `roughness / length` (3.79)/(3.80) uses
    a consistent ratio.
    """
    reynolds_a = np.asarray(reynolds, dtype=float)
    mach_a = np.asarray(mach, dtype=float)
    roughness_ratio = roughness / length

    # (3.79): R_crit depends only on roughness_ratio -- computed once, not per Reynolds element.
    r_crit = 51.0 * roughness_ratio ** (-1.039)

    # (3.78)/(3.81): smooth-turbulent base coefficient, with the low-Re floor folded in.
    # `np.where` evaluates both branches eagerly, so `log` would see Reynolds=0 (an ordinary
    # Mach=0 input) for real and raise a RuntimeWarning even though that branch is discarded --
    # clip the log's argument to the floor's own boundary first; the clipped value is never
    # selected by the outer `np.where` when reynolds_a < 1e4.
    safe_reynolds = np.where(reynolds_a < 1.0e4, 1.0e4, reynolds_a)
    turbulent_base = np.where(
        reynolds_a < 1.0e4,
        1.48e-2,
        1.0 / (1.50 * np.log(safe_reynolds) - 5.6) ** 2,
    )
    # (3.80): roughness-limited base coefficient -- constant over Reynolds (depends only on
    # roughness_ratio), the asymptotic fully-rough value.
    roughness_base = 0.032 * roughness_ratio**0.2

    # (3.82)-(3.84): hard switch at Ma=1, no blending (decision 1).
    subsonic = mach_a <= 1.0
    turbulent_corrected = np.where(
        subsonic,
        turbulent_base * (1.0 - 0.1 * mach_a**2),  # (3.82)
        turbulent_base / (1.0 + 0.15 * mach_a**2) ** 0.58,  # (3.83)
    )
    roughness_corrected_raw = np.where(
        subsonic,
        roughness_base * (1.0 - 0.1 * mach_a**2),  # (3.82)
        roughness_base / (1.0 + 0.18 * mach_a**2),  # (3.84)
    )
    # Floor rule (decision 2): the roughness-limited value is never used below the turbulent one.
    roughness_corrected = np.maximum(roughness_corrected_raw, turbulent_corrected)

    # Regime selection (decision 3): per-Mach Reynolds compared against the once-computed R_crit.
    return np.where(reynolds_a > r_crit, roughness_corrected, turbulent_corrected)


def friction_cd(geometry: VehicleGeometry, flow: FlowReference, mach: np.ndarray) -> np.ndarray:
    """`C_fric`, (3.85) -- skin friction already converted to `S_ref`.

    **Referenced to `geometry.reference_area` (`S_ref`)**, not to the wetted area
    `skin_friction_coefficient` itself is referenced to -- (3.85) is the one term in this stage's
    drag build-up whose governing equation performs that rescale directly, so there is no
    separate area-ratio multiply elsewhere in this module (architecture §7.1/§7.2).

    Uses `flow.reynolds(mach)` for the per-Mach Reynolds number, `geometry.total_length` as the
    thesis's `L`/`Lt` reference length for the roughness ratio (3.79)/(3.80), and
    `geometry.wetted_area_body` / `geometry.wetted_area_fins` (RP-017's derived properties,
    `wetted_area_fins` already counting both sides of every fin) for the (3.85) area terms.

    Raises `ModelError` if `flow.reference_length` disagrees with `geometry.total_length`: (3.79)/
    (3.80)'s roughness ratio and `flow.reynolds(mach)`'s Re must share the same thesis length
    scale `L`/`Lt` (`flow.py`'s own module docstring: `FlowReference.reference_length` is meant to
    always be `geometry.total_length`) -- a mismatched `flow` would otherwise silently combine two
    different length scales into a physically inconsistent `C_fric`, the same "fail loudly"
    rule `FlowReference.from_atmosphere` already applies to its own adapter mismatch.
    """
    mach_a = np.asarray(mach, dtype=float)
    length = geometry.total_length
    if not math.isclose(flow.reference_length, length, rel_tol=_LENGTH_CONSISTENCY_RTOL):
        raise ModelError(
            f"friction_cd requires flow.reference_length ({flow.reference_length!r}) to match "
            f"geometry.total_length ({length!r}) -- (3.79)/(3.80)'s roughness ratio and "
            "flow.reynolds(mach)'s Re must share the same thesis length scale L/Lt."
        )
    reynolds = flow.reynolds(mach_a)

    c_fc = skin_friction_coefficient(
        reynolds, mach_a, roughness=geometry.surface_roughness_m, length=length
    )

    # (3.85): body curvature form factor (1 + 1/(2*f_B)) and fin thickness form factor
    # (1 + 2*t/c_bar) -- the latter is why fin thickness does not reappear as a separate pressure-
    # drag term elsewhere in this stage (openrocket-aero-proposal.md §2.1).
    fineness_ratio = geometry.fineness_ratio
    body_term = (1.0 + 1.0 / (2.0 * fineness_ratio)) * geometry.wetted_area_body
    fin_term = (
        1.0 + 2.0 * geometry.fins.thickness / geometry.mean_aerodynamic_chord
    ) * geometry.wetted_area_fins

    return c_fc * (body_term + fin_term) / geometry.reference_area
