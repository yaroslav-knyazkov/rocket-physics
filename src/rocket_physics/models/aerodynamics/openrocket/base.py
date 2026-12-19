"""`models/aerodynamics/openrocket/base.py` (RP-025, OpenRocket-aerodynamics stage, §7.6):
base drag and the inter-component annulus-step term, `openrocket-aero-proposal.md`'s thesis
eq. (3.94) plus the loop-body logic of OpenRocket's own `BarrowmanCalculator.calculateBaseDrag`
(`dev/docs/stoney-c3-research-notes.md` §2, Java source quoted verbatim there).

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1.** It imports
`rocket_physics.config.geometry` downward (L0) only -- nothing sideways from this stage's own
L1 siblings, and nothing upward.

Two distinct things, matching §7.6's own split (and `DragBreakdown`'s two separate fields,
architecture §7.1):

1. **`base_cd_component(mach)`** -- (3.94)'s bare per-Mach coefficient, `0.12 + 0.13*Ma**2`
   subsonic, `0.25/Ma` supersonic. A small, standalone, pure function with a stable public
   signature: RP-023's `transitions.py` imports it **sideways** (both L1) for its own boattail
   term, so its signature must not change without updating that caller too.
2. **`base_cd` / `base_step_cd`** -- the two halves of the full base-drag build-up, kept as two
   separate functions (rather than one function returning a combined total, or a tuple) so
   RP-028's `drag_buildup` can hand each straight to its own `DragBreakdown.base` /
   `DragBreakdown.base_step` field without having to unpack or re-split anything.

   - `base_cd` -- the **terminal** base-drag term: `base_cd_component(mach)` against the full
     disk of the aft-most body component's diameter, minus the thrusting motor's exit area.
     This is `calculateBaseDrag`'s final `if (radius > 0)` block.
   - `base_step_cd` -- the **inter-component annulus-step** term: for every consecutive pair of
     body components where there is a rearward diameter step-down (legal per RP-017's §4.3 rule
     3/D3 -- in this project's schema the only place such a step can occur is between the
     component preceding `tail_transition` and `tail_transition.fore_diameter` itself, since
     every other adjacent pair is forced to match exactly by `VehicleGeometry`'s own
     validators), `base_cd_component(mach) * pi*(r_upstream**2 - r_downstream**2) /
     reference_area`, summed over all such steps. This is `calculateBaseDrag`'s loop body.
     **Identically zero on any geometry that passes RP-017's continuity rule** -- not merely
     small, since there is then no step to sum at all.

**Burning/coasting switch.** Neither function reads `config/motor.py` -- both are pure
functions of their own arguments. `base_cd`'s `motor_exit_area` is the caller's responsibility:
`0.0` while coasting, `nozzle_exit_area` while the motor thrusts. The eventual caller is
RP-028's `drag_buildup(..., burning: bool)`, which decides which value to pass (architecture
§7.6) -- this module has no opinion on `burning` at all.
"""

# Implements: eq:aero:base-drag
# Implements: eq:aero:base-step

from __future__ import annotations

import math

import numpy as np

from rocket_physics.config.geometry import BodyTube, NoseCone, Transition, VehicleGeometry
from rocket_physics.errors import ModelError

_BodyComponent = NoseCone | BodyTube | Transition

# Rearward-step tolerance for base_step_cd's own "is this actually a step, or just float slop"
# decision -- mirrors config/geometry.py's GEOMETRY_CONTINUITY_RTOL (representation slop only,
# not a physical claim): a pair whose diameters agree within this tolerance is treated as a
# continuous joint (contributes exactly 0.0), not a vanishingly small annulus.
_STEP_RTOL = 1e-9

# Absolute tolerance for base_cd's own "is this area genuinely negative, or just float slop at
# the documented motor_exit_area == pi/4*d_base**2 zero case" decision -- same representation
# -slop reasoning as _STEP_RTOL, just absolute (an area can legitimately be exactly 0).
_AREA_ATOL = 1e-12


def base_cd_component(mach: np.ndarray) -> np.ndarray:
    """(3.94): `C_D,base(Ma) = 0.12 + 0.13*Ma**2` for `Ma <= 1` (subsonic), `0.25/Ma` for
    `Ma > 1` (supersonic). Vectorized over `mach`.

    The two branches agree exactly at `Ma = 1` (`0.12+0.13 = 0.25 = 0.25/1`) -- unlike
    `stagnation_cd`'s own Ma=1 kink, this formula has no discontinuity there.

    **Public surface note:** this exact name and signature is imported *sideways* (both L1) by
    RP-023's `transitions.py` for its own boattail term -- do not change it without updating
    that caller.
    """
    mach_a = np.asarray(mach, dtype=float)
    subsonic = mach_a <= 1.0
    # np.where evaluates both branches eagerly, so the discarded supersonic branch would divide
    # by zero for an ordinary Ma=0 input -- clip away from the singularity first (same
    # "safe_*" pattern friction.py's skin_friction_coefficient and nose_wave.py's
    # _conical_pressure_cd both use).
    safe_mach = np.where(mach_a == 0.0, 1.0, mach_a)
    return np.where(subsonic, 0.12 + 0.13 * mach_a**2, 0.25 / safe_mach)


def _aft_diameter(component: _BodyComponent) -> float:
    """The diameter where `component` meets whatever follows it -- mirrors `config/geometry
    .py`'s own private `_aft_diameter`, reimplemented here (that helper is not part of
    `VehicleGeometry`'s public surface) rather than imported, since this module only needs this
    one small piece of it."""
    if isinstance(component, NoseCone):
        return component.base_diameter
    if isinstance(component, BodyTube):
        return component.diameter
    return component.aft_diameter


def _fore_diameter(component: _BodyComponent) -> float:
    """The diameter where `component` meets whatever precedes it. Never called with a
    `NoseCone` -- the nose is always `body_components[0]`, so it never appears as the
    downstream half of a step pair in `base_step_cd`'s loop."""
    if isinstance(component, BodyTube):
        return component.diameter
    assert isinstance(component, Transition)
    return component.fore_diameter


def base_cd(
    geometry: VehicleGeometry,
    mach: np.ndarray,
    *,
    motor_exit_area: float,
    reference_area: float,
) -> np.ndarray:
    """The **terminal** base-drag term (half 1 of §7.6): `base_cd_component(mach) * (pi/4 *
    d_base**2 - motor_exit_area) / reference_area`, where `d_base` is
    `geometry.base_diameter` (RP-017's derived property -- the aft-most diameter of the last
    body component).

    Already rescaled to `reference_area` by construction (architecture §7.1) -- the caller
    passes `geometry.reference_area` for `S_ref`.

    `motor_exit_area` is the caller's responsibility (module docstring's "Burning/coasting
    switch"): `0.0` while coasting, `nozzle_exit_area` while the motor thrusts. A base the same
    size as the motor exit generates no base drag at all (`motor_exit_area ==
    pi/4*d_base**2` makes this function return exactly `0.0`, §7.6's own stated sanity check).

    Raises `ModelError` if `motor_exit_area` exceeds the base disk area: architecture §12.4's
    Class D invariant requires every `DragBreakdown` term to be non-negative across the Mach
    grid, so a base physically smaller than the motor's own nozzle exit (a build error, not a
    case this function should silently clamp or paper over) fails loudly here instead of
    propagating a negative `C_D,base` into the assembled total.
    """
    mach_a = np.asarray(mach, dtype=float)
    d_base = geometry.base_diameter
    area = math.pi / 4.0 * d_base**2 - motor_exit_area
    if area < 0.0 and not math.isclose(area, 0.0, abs_tol=_AREA_ATOL):
        raise ModelError(
            f"base_cd: motor_exit_area={motor_exit_area!r} exceeds the base disk area "
            f"(pi/4*d_base**2={math.pi / 4.0 * d_base**2!r}, d_base={d_base!r}) -- a base "
            "smaller than the motor's own nozzle exit is not physically meaningful geometry."
        )
    area = max(area, 0.0)
    return base_cd_component(mach_a) * area / reference_area


def base_step_cd(
    geometry: VehicleGeometry,
    mach: np.ndarray,
    *,
    reference_area: float,
) -> np.ndarray:
    """The **inter-component annulus-step** term (half 2 of §7.6, D3 option A):
    `base_cd_component(mach) * pi*(r_upstream**2 - r_downstream**2) / reference_area`, summed
    over every consecutive pair of `geometry.body_components` where there is a rearward
    diameter step-down (`r_upstream > r_downstream`) -- `calculateBaseDrag`'s loop body
    (`dev/docs/stoney-c3-research-notes.md` §2).

    **Identically zero on a geometry that passes RP-017's §4.3 continuity rule** -- every
    adjacent pair except the one preceding `tail_transition` is already forced to match exactly
    by `VehicleGeometry`'s own validators, and `tail_transition.fore_diameter` is the one slot
    RP-017 deliberately leaves unvalidated for exactly this reason.

    Raises `ModelError` on a *forward*-facing step (`r_upstream < r_downstream`): RP-017's own
    continuity rule already rejects that geometry before it would ever reach here, so seeing one
    at this layer means a bug upstream, not a case to silently handle.
    """
    mach_a = np.asarray(mach, dtype=float)
    components = geometry.body_components
    total = np.zeros_like(mach_a)
    for upstream, downstream in zip(components[:-1], components[1:], strict=True):
        r_upstream = _aft_diameter(upstream) / 2.0
        r_downstream = _fore_diameter(downstream) / 2.0
        if math.isclose(r_upstream, r_downstream, rel_tol=_STEP_RTOL):
            continue
        if r_upstream < r_downstream:
            raise ModelError(
                "base_step_cd: found a forward-facing step "
                f"(r_upstream={r_upstream!r} < r_downstream={r_downstream!r}) between "
                f"{type(upstream).__name__} and {type(downstream).__name__} -- "
                "VehicleGeometry's own continuity validation should have rejected this "
                "geometry before it ever reached base_step_cd."
            )
        area = math.pi * (r_upstream**2 - r_downstream**2)
        total = total + base_cd_component(mach_a) * area / reference_area
    return total
