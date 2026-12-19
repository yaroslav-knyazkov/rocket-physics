"""`models/aerodynamics/openrocket/shapes.py` (RP-018, OpenRocket-aerodynamics stage, §5.2):
radius profile `r(x)`, wetted area, enclosed volume and planform area for each of the six
`NoseShape`s `config/geometry.py` declares -- `conical`, `ogive`, `ellipsoid`, `power`,
`parabolic`, `haack`.

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1.** It imports
`config/geometry.py`'s `NoseShape` type downward (L0 -> this is fine), never the reverse.
`VehicleGeometry.body_radius_at`/`wetted_area_body` (L0) stay cone-only for every nose shape, as
RP-017 left them -- L0 may not import an L1 module (`config`=0, `models`=1 in
`LAYER_OF_MODULE`; `tests/test_layering.py`'s
`test_no_module_under_src_imports_a_higher_layer_than_its_own` would fail the moment
`config/geometry.py` imported this package). A later L1-level consumer
(`nose_wave.py`, `normal_force.py`, `buildup.py` -- architecture §5.2, later tickets of this
stage) is expected to read `VehicleGeometry.nose`'s raw fields directly and call this module's
functions itself, rather than trusting `VehicleGeometry.wetted_area_body`/`body_radius_at` for
anything beyond `shape="conical"`. See `dev/docs/rp018-notes.md` for the full reasoning -- this
is a deliberate deviation from a parenthetical in this ticket's own brief that would have had L0
import L1.

Every function shares one call signature across all six shapes (`shape, parameter, length,
base_radius, x` or the no-`x` variants for the three integrals) even though `conical` and
`ellipsoid` ignore `parameter` entirely -- `SHAPE_PARAMETER_RANGES` in `config/geometry.py` pins
both of those to the single value `0.0` (not merely "unconstrained"), so a caller cannot pass a
`parameter` that would silently do nothing while looking meaningful.

`wetted_area`/`enclosed_volume`/`planform_area` use `scipy.integrate.quad` uniformly for every
shape, including `conical` -- a closed form exists for `conical` (the comments beside each
function give it) and is used only as this module's own regression target
(`tests/unit/models/aerodynamics/test_openrocket_shapes.py`), per the architecture's own
"accuracy over speed" decision for this helper: build-time only, never a hot path.

`ogive`'s `parameter>0` ("secant blend") is a documented approximation, not OpenRocket's own
secant-ogive formula -- see `_ogive_radius_at`'s docstring and `dev/docs/rp018-notes.md`.
"""

from __future__ import annotations

import math
from collections.abc import Callable

from scipy.integrate import quad

from rocket_physics.config.geometry import NoseShape

_RadiusFn = Callable[[float, float, float, float], float]
# (parameter, length, base_radius, x) -> float, shared by both the radius and the derivative
# dispatch tables below.


def _conical_radius_at(parameter: float, length: float, base_radius: float, x: float) -> float:
    del parameter  # ignored -- SHAPE_PARAMETER_RANGES["conical"] pins it to 0.0
    return base_radius * x / length


def _conical_radius_derivative(
    parameter: float, length: float, base_radius: float, x: float
) -> float:
    del parameter, x
    return base_radius / length


def _ogive_tangent_rho(length: float, base_radius: float) -> float:
    """The tangent-ogive radius of curvature (Wikipedia "nose cone design" / standard rocketry
    references): the unique circle radius that both passes through `(0, 0)` and `(length,
    base_radius)` *and* is tangent to the cylinder at the base -- the only `rho` for which
    `r(0) = 0` holds exactly (see `_ogive_radius_at`'s docstring for why a true secant ogive,
    `rho != rho_tangent`, breaks that boundary condition instead)."""
    return (base_radius**2 + length**2) / (2 * base_radius)


def _ogive_tangent_radius_at(length: float, base_radius: float, x: float) -> float:
    rho = _ogive_tangent_rho(length, base_radius)
    # Clamp against float noise at the boundaries (the sqrt argument is exactly 0 at x=0 and
    # x=length in exact arithmetic; a tiny negative due to rounding would otherwise raise).
    inner = max(0.0, rho**2 - (length - x) ** 2)
    return math.sqrt(inner) + base_radius - rho


def _ogive_tangent_radius_derivative(length: float, base_radius: float, x: float) -> float:
    rho = _ogive_tangent_rho(length, base_radius)
    inner = max(1e-300, rho**2 - (length - x) ** 2)
    return (length - x) / math.sqrt(inner)


def _ogive_radius_at(parameter: float, length: float, base_radius: float, x: float) -> float:
    """Tangent ogive (`parameter=0`) exactly; `parameter>0` blends linearly toward the conical
    profile, as a documented, deliberately approximate stand-in for OpenRocket's own
    secant-ogive blend (ticket RP-018: "implement the standard tangent ogive closed form for
    kappa=0 and documented approximate secant blending for kappa>0, and note the limitation").

    A *true* secant ogive (a circular arc with `rho` larger than `_ogive_tangent_rho`) does not
    pass through `r(0) = 0` for any `rho != rho_tangent` -- it has a blunt, non-zero-radius tip
    instead, which conflicts with the `r(0) = 0` nose contract every other shape (and
    `VehicleGeometry.body_radius_at`'s nose branch) relies on. This blend keeps that contract
    exactly (`parameter=1` reduces to the conical profile, not a true full secant ogive) at the
    cost of not matching OpenRocket's own kappa formula for `parameter>0`. See
    `dev/docs/rp018-notes.md`."""
    tangent = _ogive_tangent_radius_at(length, base_radius, x)
    if parameter == 0.0:
        return tangent
    conical = _conical_radius_at(parameter, length, base_radius, x)
    return (1.0 - parameter) * tangent + parameter * conical


def _ogive_radius_derivative(
    parameter: float, length: float, base_radius: float, x: float
) -> float:
    tangent_deriv = _ogive_tangent_radius_derivative(length, base_radius, x)
    if parameter == 0.0:
        return tangent_deriv
    conical_deriv = _conical_radius_derivative(parameter, length, base_radius, x)
    return (1.0 - parameter) * tangent_deriv + parameter * conical_deriv


def _ellipsoid_radius_at(parameter: float, length: float, base_radius: float, x: float) -> float:
    del parameter  # ignored -- SHAPE_PARAMETER_RANGES["ellipsoid"] pins it to 0.0
    fraction = (length - x) / length
    inner = max(0.0, 1.0 - fraction**2)
    return base_radius * math.sqrt(inner)


def _ellipsoid_radius_derivative(
    parameter: float, length: float, base_radius: float, x: float
) -> float:
    del parameter
    fraction = (length - x) / length
    inner = max(1e-300, 1.0 - fraction**2)
    return base_radius * fraction / (length * math.sqrt(inner))


def _power_radius_at(parameter: float, length: float, base_radius: float, x: float) -> float:
    return base_radius * (x / length) ** parameter


def _power_radius_derivative(
    parameter: float, length: float, base_radius: float, x: float
) -> float:
    # At parameter=0 this is exactly 0 for any x>0 (0 * (x/length)**-1), matching the derivative
    # of the constant function _power_radius_at reduces to -- no special case needed.
    return base_radius * parameter * (x / length) ** (parameter - 1) / length


def _parabolic_radius_at(parameter: float, length: float, base_radius: float, x: float) -> float:
    fraction = x / length
    return base_radius * (2 * fraction - parameter * fraction**2) / (2 - parameter)


def _parabolic_radius_derivative(
    parameter: float, length: float, base_radius: float, x: float
) -> float:
    fraction = x / length
    return base_radius * (2 - 2 * parameter * fraction) / ((2 - parameter) * length)


def _haack_theta(length: float, x: float) -> float:
    arg = max(-1.0, min(1.0, 1.0 - 2.0 * x / length))
    return math.acos(arg)


def _haack_radius_at(parameter: float, length: float, base_radius: float, x: float) -> float:
    theta = _haack_theta(length, x)
    inner = max(0.0, theta - math.sin(2 * theta) / 2 + parameter * math.sin(theta) ** 3)
    return (base_radius / math.sqrt(math.pi)) * math.sqrt(inner)


def _haack_radius_derivative(
    parameter: float, length: float, base_radius: float, x: float
) -> float:
    theta = _haack_theta(length, x)
    sin_theta = math.sin(theta)
    f = max(1e-300, theta - math.sin(2 * theta) / 2 + parameter * sin_theta**3)
    df_dtheta = 1 - math.cos(2 * theta) + 3 * parameter * sin_theta**2 * math.cos(theta)
    if sin_theta == 0.0:
        # Exact boundary (x=0 or x=length) -- quad's Gauss-Kronrod nodes never land here in
        # practice (they are strictly interior), but guard anyway rather than divide by zero.
        return 0.0
    dtheta_dx = 2.0 / (length * sin_theta)
    return (base_radius / math.sqrt(math.pi)) * df_dtheta * dtheta_dx / (2 * math.sqrt(f))


_RADIUS_FNS: dict[NoseShape, _RadiusFn] = {
    "conical": _conical_radius_at,
    "ogive": _ogive_radius_at,
    "ellipsoid": _ellipsoid_radius_at,
    "power": _power_radius_at,
    "parabolic": _parabolic_radius_at,
    "haack": _haack_radius_at,
}

_RADIUS_DERIVATIVE_FNS: dict[NoseShape, _RadiusFn] = {
    "conical": _conical_radius_derivative,
    "ogive": _ogive_radius_derivative,
    "ellipsoid": _ellipsoid_radius_derivative,
    "power": _power_radius_derivative,
    "parabolic": _parabolic_radius_derivative,
    "haack": _haack_radius_derivative,
}


def radius_at(
    shape: NoseShape, parameter: float, length: float, base_radius: float, x: float
) -> float:
    """Body radius at axial station `x` in `[0, length]`, per `shape`'s own profile (module
    docstring). `parameter` is the shape's own kappa/n/k/C (`config/geometry.py`'s
    `shape_parameter`) -- `conical` and `ellipsoid` ignore it."""
    return _RADIUS_FNS[shape](parameter, length, base_radius, x)


def _radius_derivative(
    shape: NoseShape, parameter: float, length: float, base_radius: float, x: float
) -> float:
    """`d(radius_at)/dx` -- the slope term `wetted_area`'s arc-length integrand needs. Private:
    callers outside this module have no use for a bare derivative."""
    return _RADIUS_DERIVATIVE_FNS[shape](parameter, length, base_radius, x)


def wetted_area(shape: NoseShape, parameter: float, length: float, base_radius: float) -> float:
    """Lateral surface area, `integral_0^length 2*pi*r(x)*sqrt(1 + r'(x)**2) dx`
    (`scipy.integrate.quad`, every shape including `conical` -- module docstring). For `conical`
    this closed form exists and is this module's own regression target: `pi * base_radius *
    sqrt(base_radius**2 + length**2)` (a right-circular-cone's lateral area)."""

    def integrand(x: float) -> float:
        r = radius_at(shape, parameter, length, base_radius, x)
        r_prime = _radius_derivative(shape, parameter, length, base_radius, x)
        return 2 * math.pi * r * math.sqrt(1 + r_prime**2)

    area, _ = quad(integrand, 0.0, length)
    return area


def enclosed_volume(shape: NoseShape, parameter: float, length: float, base_radius: float) -> float:
    """`integral_0^length pi*r(x)**2 dx` (`scipy.integrate.quad`). For `conical` this closed form
    exists and is this module's own regression target: `pi * base_radius**2 * length / 3`."""

    def integrand(x: float) -> float:
        return math.pi * radius_at(shape, parameter, length, base_radius, x) ** 2

    volume, _ = quad(integrand, 0.0, length)
    return volume


def planform_area(shape: NoseShape, parameter: float, length: float, base_radius: float) -> float:
    """One side's silhouette area, `integral_0^length r(x) dx` (`scipy.integrate.quad`). For
    `conical` this closed form exists and is this module's own regression target: `base_radius *
    length / 2` (a right triangle)."""

    def integrand(x: float) -> float:
        return radius_at(shape, parameter, length, base_radius, x)

    area, _ = quad(integrand, 0.0, length)
    return area
