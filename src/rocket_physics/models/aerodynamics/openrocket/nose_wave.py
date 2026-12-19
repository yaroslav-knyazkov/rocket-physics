"""`models/aerodynamics/openrocket/nose_wave.py` (RP-022, OpenRocket-aerodynamics stage, §7.3):
nose-cone transonic/supersonic pressure drag, route-selected by `NoseShape` exactly as
OpenRocket's own `calculateNoseInterpolator` switches (`dev/docs/stoney-c3-research-notes.md`
§1): `conical`/`ogive` via the closed-form (3.86)/(3.87)/(B.3)-(B.6)/(B.8); the other four shapes
via the Stoney `C_3` tables (`stoney_data.py`) and the fineness-ratio extrapolation (B.9).

**`nose_pressure_cd` is referenced to the nose's own frontal area, NOT `S_ref`.** A later ticket
(RP-028's assembly) rescales to `S_ref` when combining this term with the rest of the drag
build-up. This is deliberate -- the architecture doc flags area bookkeeping as "the single most
common place to introduce a silent factor error" in this stage, and `friction_cd`
(`friction.py`) is the one term whose own governing equation performs the `S_ref` rescale itself;
this module's governing equations (B.3)-(B.9) do not, so neither does this function.

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1**, same as its two
siblings landed in this same ticket (`stagnation.py`, `stoney_data.py`). It imports
`rocket_physics.config.geometry.NoseShape` downward (L0), `rocket_physics.constants
.ISA_SPECIFIC_HEAT_RATIO` downward (L0), `rocket_physics.errors.ModelError` (cross-cutting, layer
-1), and `stagnation`/`stoney_data` sideways (both L1, same package) -- never anything upward.

### The `Ma=0.8` judgment call (ticket's own explicit instruction)

`openrocket-aero-proposal.md`'s own text for (3.87) reads: "`a`, `b` fitted so that the value and
the derivative match the transonic method at its lower bound (`M = 0.8`)." For `conical`'s own
three-regime split (subsonic (3.87) on `[0, 1)`, a polynomial bridge on `[1, 1.3)`, (B.4) on
`[1.3, inf)`), the bridge's own domain starts at `Ma=1`, not `0.8` -- so "the transonic method ...
at `M=0.8`" cannot mean "evaluate the bridge polynomial at its own boundary", since `0.8` is not
one. It is read here as: **(B.4) itself, generalized to be defined for any `Ma != 1` (not only
`Ma >~ 1.3`) via `beta = sqrt(|Ma**2 - 1|)`** -- the exact compressibility factor `flow.py`'s own
`FlowReference.beta` already defines for this stage, eq (3.13) -- **evaluated at `Ma=0.8`**. This
reading was chosen over "extrapolate the narrow `[1, 1.3]` bridge polynomial backward to `0.8`"
because the latter was tried first and is numerically unstable (the bridge's curvature, tuned to
match the steep (B.5) derivative at `Ma=1`, swings to an unphysical *negative* `C_D` and a large
negative fitted exponent `b` when extrapolated only `0.2` below its own domain -- confirmed by
hand calculation during this ticket's own development, not asserted blind). The `beta`-based
reading instead gives a smooth, positive, well-conditioned fit target across every fineness ratio
and joint angle this ticket's tests exercise (an exception is a large `joint_angle_deg` on a very
slender nose, where `C_D,M=0` from (3.86) can exceed the fit target itself -- `_conical_pressure_cd`
raises `ModelError` rather than silently dividing by a near-zero target in that case). See
`dev/docs/rp022-notes.md` for the full numeric trail.

### (3.86)'s joint term

`C_D,M=0 = 0.8 * sin**2(phi)` is added as a Mach-independent constant to `conical`/`ogive` (and,
through them, to the `n=1`/`k=0` endpoints of the `power`/`parabolic` blends below) and nowhere
else. Per the thesis, it is **not** Prandtl-corrected and is valid only at low subsonic speed --
this module does not attempt either correction; it is a flat additive offset by construction.

### Parameter blending (`power`/`parabolic`/`haack`)

Each of these three shapes blends **piecewise-linearly in its own `shape_parameter`** between
whole `nose_pressure_cd`-equivalent *curves* (each already fineness-and-Mach-dependent), not
between raw `C_3` table values before (B.9) is applied -- i.e. (B.9) is applied to each
Stoney-table node independently, and the blend happens on the resulting `C_D` curves. At a node's
own breakpoint, the blend weight is exactly `0` or `1`, so `nose_pressure_cd` there reproduces
that single node's own curve exactly (tested). `haack`'s two nodes (`VON_KARMAN_C3`/`LV_HAACK_C3`)
are blended directly over this project's own `shape_parameter in [0, 1]` range (`config/geometry
.py`'s `SHAPE_PARAMETER_RANGES["haack"]`) -- OpenRocket's own internal blend coordinate `p = C*3`
(where its own `C in [0, 1/3]`) is not reproduced numerically; it is the same blend, relabelled to
this project's own full-range parameter, since both ends map to the same two tables either way.
"""

# Implements: eq:aero:nose-joint
# Implements: eq:aero:nose-pressure
# Implements: eq:aero:nose-ogive
# Implements: eq:aero:nose-stoney

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np

from rocket_physics.config.geometry import NoseShape
from rocket_physics.constants import ISA_SPECIFIC_HEAT_RATIO
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket import stoney_data
from rocket_physics.models.aerodynamics.openrocket.stagnation import stagnation_cd

_FIT_MACH = 0.8  # (3.87)'s own stated fit point -- see module docstring's judgment-call section.
_BRIDGE_UPPER_MACH = 1.3  # (B.4)'s own stated validity floor; the bridge's own upper end.
_MIN_FIT_TARGET = 1e-9  # guards the (3.87) fit's own division by (near-)zero -- module docstring.


def _beta(mach: float | np.ndarray) -> np.ndarray:
    """`sqrt(|Ma**2 - 1|)` -- eq (3.13), the same quantity `flow.py`'s `FlowReference.beta`
    computes, reimplemented standalone here (this module has no `FlowReference` instance to call
    it on, and the formula needs nothing but `mach`). Accepts a bare scalar `float` too (both
    `_conical_pressure_cd`'s own fit-point evaluations, at `Ma=0.8`/`1.3`, pass one) as well as an
    `np.ndarray`."""
    mach_a = np.asarray(mach, dtype=float)
    return np.sqrt(np.abs(mach_a**2 - 1.0))


def _conical_closed_form(sin_eps: float, mach: float | np.ndarray) -> np.ndarray:
    """(B.4), `2.1*sin(eps)**2 + 0.5*sin(eps)/beta(Ma)` -- generalized via `_beta` so it is
    defined for any `Ma != 1`, not only `Ma >~ 1.3` (module docstring). For `Ma >~ 1.3` this is
    exactly (B.4) as stated (`beta(Ma) = sqrt(Ma**2 - 1)` there); for `Ma < 1` it is this ticket's
    own extension, used only as (3.87)'s fit target."""
    beta = _beta(mach)
    return 2.1 * sin_eps**2 + 0.5 * sin_eps / beta


def _conical_closed_form_derivative(sin_eps: float, mach: float | np.ndarray) -> np.ndarray:
    """`d/dMa` of `_conical_closed_form`, analytic. `beta(Ma)**2 = sign(1 - Ma**2) * (1 -
    Ma**2)`, so `d(1/beta)/dMa = sign(1 - Ma**2) * Ma / beta**3` -- this one formula covers both
    `Ma < 1` (positive, the fit target's own slope) and `Ma > 1` (negative, matching (B.5)'s own
    sign convention at `Ma=1`'s boundary) without a branch."""
    mach_a = np.asarray(mach, dtype=float)
    beta = _beta(mach_a)
    sign = np.sign(1.0 - mach_a**2)
    return 0.5 * sin_eps * sign * mach_a / beta**3


def _conical_pressure_cd(
    parameter: float, fineness: float, joint_angle_deg: float, mach: np.ndarray
) -> np.ndarray:
    """(3.86)/(3.87)/(B.3)-(B.6): the three-Mach-regime conical pressure-drag curve. `parameter`
    is accepted (not used) only so every shape in `_PRESSURE_CD_FNS` shares one call signature,
    the same convention `shapes.py`'s `_RADIUS_FNS` dispatch table uses."""
    del parameter  # ignored -- conical has no shape_parameter/Stoney-table dependence.
    mach_a = np.asarray(mach, dtype=float)

    eps = math.atan(1.0 / (2.0 * fineness))  # (B.3): tan(eps) = 1/(2*f_N)
    sin_eps = math.sin(eps)

    cd_m1 = sin_eps  # (B.6): C_D,Ma=1 = 1.0 * sin(eps)
    deriv_m1 = (4.0 / (ISA_SPECIFIC_HEAT_RATIO + 1.0)) * (1.0 - 0.5 * cd_m1)  # (B.5)

    joint_angle_rad = math.radians(joint_angle_deg)
    cd_m0 = 0.8 * math.sin(joint_angle_rad) ** 2  # (3.86)

    # (3.87)'s fit: match value + derivative of the generalized (B.4) closed form at Ma=0.8.
    fit_value = _conical_closed_form(sin_eps, _FIT_MACH)
    fit_deriv = _conical_closed_form_derivative(sin_eps, _FIT_MACH)
    target = fit_value - cd_m0
    # fit_deriv is always strictly positive here (Ma=0.8 < 1, module docstring's derivative
    # derivation) -- target <= 0 (not just "close to 0") is exactly the condition under which the
    # fitted exponent `b = _FIT_MACH * fit_deriv / target` comes out <= 0, which makes `coefficient
    # * mach_a**exponent` diverge to +-inf at Ma=0.0 (an ordinary input, never discarded by any
    # np.where branch) instead of settling to the finite cd_m0 a positive exponent would give.
    # Code-review finding: the earlier `abs(target) < _MIN_FIT_TARGET` guard only caught target
    # near 0 and silently let a clearly negative target (and the resulting -inf) through.
    if target <= _MIN_FIT_TARGET:
        raise ModelError(
            "nose_pressure_cd('conical', ...): the (3.87) subsonic fit target is non-positive "
            f"(fineness={fineness!r}, joint_angle_deg={joint_angle_deg!r}, target={target!r}) -- "
            "the (3.86) joint term meets or exceeds the Ma=0.8 closed-form value, so a power law "
            "with a finite, physically sensible (positive) exponent cannot be fitted through both."
        )
    exponent = _FIT_MACH * fit_deriv / target
    coefficient = target / (_FIT_MACH**exponent)

    # [1.0, 1.3) bridge: the quadratic in t=Ma-1 uniquely determined by the three conditions the
    # ticket/thesis give (value+derivative at Ma=1 from (B.6)/(B.5), value at Ma=1.3 from (B.4)) --
    # a genuine cubic Hermite needs a fourth condition (derivative at 1.3) the thesis does not
    # give, so this is the minimal-degree polynomial satisfying exactly what IS given (judgment
    # call; see module docstring and dev/docs/rp022-notes.md for the alternative that was tried
    # and rejected as numerically unstable when extrapolated).
    cd_at_1_3 = _conical_closed_form(sin_eps, _BRIDGE_UPPER_MACH)
    b_coeff = deriv_m1
    c_coeff = cd_m1
    a_coeff = (cd_at_1_3 - b_coeff * 0.3 - c_coeff) / 0.09

    subsonic = coefficient * mach_a**exponent + cd_m0  # (3.87), Ma in [0, 1)
    t = mach_a - 1.0
    bridge = a_coeff * t**2 + b_coeff * t + c_coeff  # Ma in [1.0, 1.3)

    # The discarded supersonic branch would divide by beta(Ma)=0 exactly at Ma=1 for any element
    # of mach_a that np.where ultimately selects the subsonic/bridge value for -- clip away from
    # the singularity first, same "safe_*" pattern friction.py's skin_friction_coefficient uses.
    safe_supersonic_mach = np.where(mach_a < _BRIDGE_UPPER_MACH, _BRIDGE_UPPER_MACH, mach_a)
    supersonic = _conical_closed_form(sin_eps, safe_supersonic_mach)  # Ma >= 1.3, (B.4)

    return np.where(
        mach_a >= _BRIDGE_UPPER_MACH,
        supersonic,
        np.where(mach_a >= 1.0, bridge, subsonic),
    )


def _ogive_pressure_cd(
    parameter: float, fineness: float, joint_angle_deg: float, mach: np.ndarray
) -> np.ndarray:
    """(B.8): the conical curve scaled by `0.72*(kappa - 0.5)**2 + 0.82` -- `1` at `kappa=0` and
    `kappa=1`, `0.82` at `kappa=0.5`. **The `0.82` factor applies only here.** Architecture §7.3 /
    this ticket both flag this as the exact bug the MATLAB reference code has (misapplying `0.82`
    to a Haack nose) -- it must never leak into `_haack_pressure_cd` or any other shape below."""
    factor = 0.72 * (parameter - 0.5) ** 2 + 0.82
    return factor * _conical_pressure_cd(0.0, fineness, joint_angle_deg, mach)


def _stoney_b9(
    table: tuple[tuple[float, ...], tuple[float, ...]], fineness: float, mach: np.ndarray
) -> np.ndarray:
    """(B.9): `C_D,pressure = C_0 * (C_3 / C_0) ** log4(f_N + 1)`, `C_0 = stagnation_cd(Ma)`,
    `C_3 = stoney_data.c3_at(table, Ma)`. `C_0` is never 0 for any real `mach` (`stagnation_cd`'s
    own module docstring/tests), so this never divides by zero; `C_3` can be exactly 0 (below a
    table's first Mach point, or literally at Ma_first for most tables), which collapses the
    whole expression to 0 for any `fineness > 0` -- the intended behaviour (module docstring)."""
    mach_a = np.asarray(mach, dtype=float)
    c0 = stagnation_cd(mach_a)
    c3 = stoney_data.c3_at(table, mach_a)
    log4_exponent = math.log(fineness + 1.0) / math.log(4.0)
    return c0 * (c3 / c0) ** log4_exponent


def _ellipsoid_pressure_cd(
    parameter: float, fineness: float, joint_angle_deg: float, mach: np.ndarray
) -> np.ndarray:
    """`ellipsoidInterpolator` directly via (B.9) -- no `shape_parameter`/joint-angle dependence
    (`ellipsoid` has neither; `SHAPE_PARAMETER_RANGES["ellipsoid"]` pins it to `0.0`)."""
    del parameter, joint_angle_deg
    return _stoney_b9(stoney_data.ELLIPSOID_C3, fineness, mach)


def _blend_nodes(
    breakpoints: tuple[float, ...],
    node_fns: tuple[Callable[[], np.ndarray], ...],
    parameter: float,
) -> np.ndarray:
    """Piecewise-linear interpolation, in `parameter`, across lazily-evaluated node curves --
    the shared mechanism `power`/`parabolic`/`haack` all use (module docstring's "Parameter
    blending" section). `node_fns[i]()` computes breakpoint `i`'s own full curve (one `np.ndarray`
    the same shape as `mach`) -- each is a Stoney-table (B.9) evaluation or a full
    `_conical_pressure_cd` call, so **only the (at most two) bracketing nodes around `parameter`
    are ever called**, not all of them (code-review finding: the earlier array-eager version
    computed every node on every call, discarding 3-4 of 5 results for `power`). `breakpoints`
    must be sorted ascending and the same length as `node_fns`; `parameter` is expected to already
    lie within `[breakpoints[0], breakpoints[-1]]` (`SHAPE_PARAMETER_RANGES` enforces this one
    layer up, at `config/geometry.py`'s validation) -- this helper fails loudly rather than
    silently clamping if that expectation is ever violated.
    """
    for lower_index in range(len(breakpoints) - 1):
        lower, upper = breakpoints[lower_index], breakpoints[lower_index + 1]
        if lower <= parameter <= upper:
            if upper == lower:  # degenerate zero-width segment -- avoid a 0/0 weight
                return node_fns[lower_index]()
            weight = (parameter - lower) / (upper - lower)
            if weight == 0.0:  # exactly at the lower breakpoint -- skip the upper node entirely
                return node_fns[lower_index]()
            if weight == 1.0:  # exactly at the upper breakpoint -- skip the lower node entirely
                return node_fns[lower_index + 1]()
            lower_curve = node_fns[lower_index]()
            upper_curve = node_fns[lower_index + 1]()
            return (1.0 - weight) * lower_curve + weight * upper_curve
    raise ModelError(
        f"nose_pressure_cd: shape_parameter={parameter!r} is outside the blend breakpoints "
        f"{breakpoints!r} -- SHAPE_PARAMETER_RANGES should have rejected this earlier."
    )


def _power_pressure_cd(
    parameter: float, fineness: float, joint_angle_deg: float, mach: np.ndarray
) -> np.ndarray:
    """`power` (`n` in `[0, 1]`): piecewise-linear in `n` between the blunt/stagnation curve
    (`n -> 0`), `X14_C3`/`X12_C3`/`X34_C3` (`n=0.25/0.5/0.75`), and the conical route (`n=1`)."""
    mach_a = np.asarray(mach, dtype=float)
    breakpoints = (0.0, 0.25, 0.5, 0.75, 1.0)
    node_fns = (
        lambda: stagnation_cd(mach_a),
        lambda: _stoney_b9(stoney_data.X14_C3, fineness, mach_a),
        lambda: _stoney_b9(stoney_data.X12_C3, fineness, mach_a),
        lambda: _stoney_b9(stoney_data.X34_C3, fineness, mach_a),
        lambda: _conical_pressure_cd(0.0, fineness, joint_angle_deg, mach_a),
    )
    return _blend_nodes(breakpoints, node_fns, parameter)


def _parabolic_pressure_cd(
    parameter: float, fineness: float, joint_angle_deg: float, mach: np.ndarray
) -> np.ndarray:
    """`parabolic` (`k` in `[0, 1]`): piecewise-linear in `k` between the conical route (`k=0`),
    `PARABOLIC_12_C3`/`PARABOLIC_34_C3` (`k=0.5/0.75`), and `PARABOLIC_FULL_C3` (`k=1`)."""
    mach_a = np.asarray(mach, dtype=float)
    breakpoints = (0.0, 0.5, 0.75, 1.0)
    node_fns = (
        lambda: _conical_pressure_cd(0.0, fineness, joint_angle_deg, mach_a),
        lambda: _stoney_b9(stoney_data.PARABOLIC_12_C3, fineness, mach_a),
        lambda: _stoney_b9(stoney_data.PARABOLIC_34_C3, fineness, mach_a),
        lambda: _stoney_b9(stoney_data.PARABOLIC_FULL_C3, fineness, mach_a),
    )
    return _blend_nodes(breakpoints, node_fns, parameter)


def _haack_pressure_cd(
    parameter: float, fineness: float, joint_angle_deg: float, mach: np.ndarray
) -> np.ndarray:
    """`haack` (`C` in `[0, 1]`, this project's own full range -- module docstring's "Parameter
    blending" section): piecewise-linear between `VON_KARMAN_C3` (`C=0`) and `LV_HAACK_C3`
    (`C=1`). No joint-angle/conical dependence at all -- unlike `power`/`parabolic`, neither of
    `haack`'s two nodes is the conical route."""
    del joint_angle_deg
    mach_a = np.asarray(mach, dtype=float)
    breakpoints = (0.0, 1.0)
    node_fns = (
        lambda: _stoney_b9(stoney_data.VON_KARMAN_C3, fineness, mach_a),
        lambda: _stoney_b9(stoney_data.LV_HAACK_C3, fineness, mach_a),
    )
    return _blend_nodes(breakpoints, node_fns, parameter)


_PRESSURE_CD_FNS = {
    "conical": _conical_pressure_cd,
    "ogive": _ogive_pressure_cd,
    "ellipsoid": _ellipsoid_pressure_cd,
    "power": _power_pressure_cd,
    "parabolic": _parabolic_pressure_cd,
    "haack": _haack_pressure_cd,
}


def nose_pressure_cd(
    shape: NoseShape,
    parameter: float,
    fineness: float,
    joint_angle_deg: float,
    mach: np.ndarray,
) -> np.ndarray:
    """Nose-cone pressure-drag coefficient, route-selected by `shape` (module docstring's route
    table), vectorized over `mach`. **Referenced to the nose's own frontal area, not `S_ref`** --
    module docstring. `fineness` is the body's own `length / diameter` fineness ratio for
    whichever body this call describes -- for a `NoseCone`, `length / base_diameter` (`f_N`); a
    later caller describing a different body (e.g. RP-023's shoulder transition, `length /
    (aft_diameter - fore_diameter)`) passes its own fineness the same way, since nothing here is
    `NoseCone`-specific. `joint_angle_deg` is (3.86)'s `phi` (`0` for a smooth tangential joint,
    `config/geometry.py`'s `NoseCone.joint_angle_deg` default)."""
    mach_a = np.asarray(mach, dtype=float)
    return _PRESSURE_CD_FNS[shape](parameter, fineness, joint_angle_deg, mach_a)
