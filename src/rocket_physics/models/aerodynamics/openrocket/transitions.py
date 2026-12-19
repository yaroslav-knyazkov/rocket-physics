"""`models/aerodynamics/openrocket/transitions.py` (RP-023, OpenRocket-aerodynamics stage, §7.4):
diameter-transition pressure drag, dispatched by `aft_diameter` vs `fore_diameter` into two
*different* governing equations (this is the user's own original question, architecture §7.4 /
`openrocket-aero-proposal.md` §4.2 -- the thesis treats the two directions asymmetrically, unlike
lift/normal-force, which is one signed formula for both).

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1.** It imports
`rocket_physics.config.geometry` downward (L0), and `nose_wave.py`/`base.py` **sideways** (both
L1, same package, RP-022/RP-025) -- never anything upward.

**Shoulder (`aft_diameter > fore_diameter`).** Reuses `nose_wave.py`'s `nose_pressure_cd`
*directly*, with no wrapper: the thesis states plainly that a shoulder's pressure drag "is
assumed to be the same as that of a nose cone, except that the reference area is the difference
between the aft and fore ends of the transition" (proposal §4.2). So: `transition.shape`/
`shape_parameter` select the nose-cone route exactly as they would for a `NoseCone`, the
transition's own fineness is `length / (aft_diameter - fore_diameter)` (the diameter
*difference*, not `aft_diameter` itself -- do not reuse `NoseCone`'s `length/base_diameter`
fineness formula verbatim), and the resulting curve (referenced to the nose's own frontal area
by `nose_pressure_cd`'s own convention) is rescaled here to the **area difference**
`pi/4 * (aft_diameter**2 - fore_diameter**2)` before being rescaled again to `S_ref`.

**`joint_angle_deg` is always `0.0` for a shoulder's own upstream joint -- not a missing field.**
`Transition` (`config/geometry.py`) deliberately has no `joint_angle_deg` field (unlike
`NoseCone`): the proposal doc states explicitly that "the non-smooth joint at the start of a
shoulder is explicitly ignored, since it raises pressure and so cannot cause separation"
(`openrocket-aero-proposal.md` lines 464-465). (3.86)'s joint term therefore does not apply to a
shoulder's own upstream joint at all; passing `joint_angle_deg=0.0` to `nose_pressure_cd` is the
textually-confirmed way to make that term vanish (`0.8*sin(0)**2 == 0`), not a stand-in for a
missing schema field.

Two requirements the user's own MATLAB reference gets wrong, inherited correctly here purely by
calling `nose_pressure_cd` as-is rather than re-deriving anything: the `0.82` ogive factor never
applies outside `shape == "ogive"`, and the supersonic branch uses the same `Ma=1..1.3` bridge
the subsonic branch uses rather than jumping straight to (B.4).

**Supersonic shoulder warning.** The thesis calls its own shoulder assumption "somewhat dubious
at supersonic velocities" (no comprehensive data set exists) and OpenRocket raises a
user-visible warning for it; this module carries that forward as a returned `bool` -- `True` if
*any* queried Mach value exceeds 1.0 for a shoulder transition, `False` otherwise (chosen over a
per-element `bool` array: the eventual consumer, RP-028's `DragBreakdown.warnings: tuple[str,
...]`, only needs a single yes/no per transition to decide whether to add one warning string, not
which specific Mach points triggered it). This module never raises or prints for this condition
-- "the run is still the best available estimate" (architecture §7.4); surfacing it is RP-028's
job. A boattail transition's own warning half of this return value is always `False`: the
architecture doc's own "Supersonic validity flag" section scopes this specific carried-forward
warning to the shoulder route only.

**Boattail (`aft_diameter < fore_diameter`).** (3.88): `C_D,pressure = (A_base/A_boattail) *
C_D,base(Ma) * f(gamma)`, `gamma = length / (fore_diameter - aft_diameter)`, `f(gamma) = 1` for
`gamma < 1`, `(3-gamma)/2` for `1 <= gamma < 3`, `0` for `gamma >= 3`. `C_D,base` is `base.py`'s
`base_cd_component(mach)` (RP-025, imported sideways). `A_base` is the annulus `pi/4 *
(fore_diameter**2 - aft_diameter**2)` (confirmed against OpenRocket's own Java source,
`dev/docs/stoney-c3-research-notes.md` §2 -- settled, not an open question here).

**This function deliberately never computes or names `A_boattail`.** The literal `(A_base /
A_boattail) * C_D,base * f(gamma) / S_ref` chain algebraically collapses -- `A_boattail` cancels
out of the ratio entirely -- to `f(gamma) * C_D,base * A_base / S_ref`, which is exactly what is
implemented below. This is the architecture doc's own instruction (§7.4): "implement it in that
collapsed form and say so in a comment, so a later reader does not 'fix' the missing
`A_boattail` into being wrong." If you are that later reader: there is no missing term, the ratio
was never dropped, it cancelled.
"""

# Implements: eq:aero:transition-shoulder
# Implements: eq:aero:transition-boattail

from __future__ import annotations

import math

import numpy as np

from rocket_physics.config.geometry import Transition, VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket.base import base_cd_component
from rocket_physics.models.aerodynamics.openrocket.nose_wave import nose_pressure_cd

_GAMMA_LOWER = 1.0  # (3.88): f(gamma)=1 below this, a 27 deg reduction angle.
_GAMMA_UPPER = 3.0  # (3.88): f(gamma)=0 at/above this, a 9 deg reduction angle.
# Boundary floating-point slop tolerance for the gamma>=3 comparison -- gamma itself is a ratio
# of two user-supplied diameters' difference, so a geometry deliberately built to sit exactly on
# the gamma=3 boundary (as this module's own test suite does) can land a few ULPs on either side
# of 3.0 purely from float subtraction; without this, that geometry would get a tiny nonzero
# leftover from the "(3-gamma)/2" branch instead of the exact 0.0 (3.88) requires at/above the
# boundary. Same convention as base.py's own _STEP_RTOL.
_GAMMA_UPPER_RTOL = 1e-9

# A transition with aft_diameter == fore_diameter is schema-legal (neither Transition's own
# field validators nor VehicleGeometry's continuity check forbid an exactly-equal pair) but is
# neither a shoulder nor a boattail -- (3.86)-(3.88)'s own fineness/gamma ratios both divide by
# the diameter difference, which is exactly zero here. Code-review finding, RP-023: this used to
# fall through to the boattail branch and crash with an unguarded ZeroDivisionError instead of
# failing loudly the way every other degenerate-geometry case in this L1 package does (compare
# base.py's own forward-facing-step ModelError). Representation-slop tolerance only, same
# reasoning as base.py's _STEP_RTOL -- not a physical claim about how close is "close enough".
_DIAMETER_EQUALITY_RTOL = 1e-9


def _shoulder_pressure_cd(
    transition: Transition, geometry: VehicleGeometry, mach_a: np.ndarray
) -> tuple[np.ndarray, bool]:
    """§7.4's shoulder route: the whole nose-cone pressure-drag machinery, referenced to the
    area difference rather than `nose_pressure_cd`'s own frontal-area convention. Module
    docstring's "Shoulder" and "Supersonic shoulder warning" sections explain the
    `joint_angle_deg=0.0` choice and the warning flag's shape."""
    fineness = transition.length / (transition.aft_diameter - transition.fore_diameter)
    if fineness <= 0.0:
        # Transition.length is `ge=0.0` (unlike NoseCone.length's `gt=0.0`), so a zero-length
        # shoulder is schema-legal and gives fineness=0.0 here (aft > fore is already guaranteed
        # by the caller, so the denominator itself is never the zero). nose_pressure_cd's own
        # formulas ((B.3) onward) assume a strictly positive fineness ratio -- (B.3)'s
        # `atan(1/(2*fineness))` divides by zero three calls deep otherwise (code-review
        # finding, RP-023), instead of failing loudly at this module's own boundary.
        raise ModelError(
            "transition_pressure_cd: shoulder transition has "
            f"length={transition.length!r}, giving fineness={fineness!r} -- a zero-length "
            "shoulder has no meaningful cone shape for nose_pressure_cd to evaluate."
        )
    cd_frontal = nose_pressure_cd(
        transition.shape, transition.shape_parameter, fineness, 0.0, mach_a
    )
    area = math.pi / 4.0 * (transition.aft_diameter**2 - transition.fore_diameter**2)
    cd_pressure = cd_frontal * area / geometry.reference_area
    supersonic_shoulder_warning = bool(np.any(mach_a > 1.0))
    return cd_pressure, supersonic_shoulder_warning


def _boattail_pressure_cd(
    transition: Transition, geometry: VehicleGeometry, mach_a: np.ndarray
) -> tuple[np.ndarray, bool]:
    """§7.4's boattail route, (3.88), in its algebraically-collapsed form -- module docstring's
    "Boattail" section explains why `A_boattail` is never named here. Never raises the
    supersonic-shoulder warning (that flag is scoped to the shoulder route only)."""
    gamma = transition.length / (transition.fore_diameter - transition.aft_diameter)
    at_or_above_upper = gamma >= _GAMMA_UPPER or math.isclose(
        gamma, _GAMMA_UPPER, rel_tol=_GAMMA_UPPER_RTOL
    )
    if gamma < _GAMMA_LOWER:
        f_gamma = 1.0
    elif at_or_above_upper:
        f_gamma = 0.0
    else:
        f_gamma = (3.0 - gamma) / 2.0
    area_base = math.pi / 4.0 * (transition.fore_diameter**2 - transition.aft_diameter**2)
    cd_pressure = f_gamma * base_cd_component(mach_a) * area_base / geometry.reference_area
    return cd_pressure, False


def transition_pressure_cd(
    transition: Transition,
    geometry: VehicleGeometry,
    mach: np.ndarray,
) -> tuple[np.ndarray, bool]:
    """Dispatches to the shoulder or boattail route by comparing `transition.aft_diameter` to
    `transition.fore_diameter` (module docstring). Output already rescaled to `S_ref`
    (`geometry.reference_area`) -- the same "already-at-S_ref" convention `friction_cd`/`base_cd`
    use. Returns `(cd_pressure, supersonic_shoulder_warning)`: the coefficient array (same shape
    as `mach`) and a single `bool`, `True` only when `transition` is a shoulder *and* any queried
    Mach value exceeds 1.0 (module docstring's "Supersonic shoulder warning" section) -- always
    `False` for a boattail.

    A pure function of its three arguments, by design (ticket's own signature requirement): a
    vehicle may have both a `mid_transition` and a `tail_transition`, and RP-028's assembly calls
    this once per transition, merging the two returned warning flags itself.
    """
    mach_a = np.asarray(mach, dtype=float)
    if math.isclose(
        transition.aft_diameter, transition.fore_diameter, rel_tol=_DIAMETER_EQUALITY_RTOL
    ):
        raise ModelError(
            "transition_pressure_cd: aft_diameter "
            f"({transition.aft_diameter!r}) equals fore_diameter "
            f"({transition.fore_diameter!r}) -- a transition with no diameter change is "
            "neither a shoulder nor a boattail; (3.86)-(3.88) both divide by that difference."
        )
    if transition.aft_diameter > transition.fore_diameter:
        return _shoulder_pressure_cd(transition, geometry, mach_a)
    return _boattail_pressure_cd(transition, geometry, mach_a)
