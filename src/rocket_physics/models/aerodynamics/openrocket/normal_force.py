"""`models/aerodynamics/openrocket/normal_force.py` (RP-027, OpenRocket-aerodynamics stage, §8):
normal-force slope and centre-of-pressure build-up -- the lift half of this stage, deliberately
narrow in scope: **numbers only, nothing that multiplies by alpha**
(`openrocket-aero-proposal.md` §3, `architecture-openrocket-aero.md` §8).

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1.** It imports
`rocket_physics.config.geometry` downward (L0) and `rocket_physics.models.aerodynamics
.openrocket.shapes` **sideways** (both L1, RP-018's own enclosed-volume quadrature, reused here
exactly as `dev/docs/rp018-notes.md` anticipated for a later L1 consumer) -- nothing upward, and
`barrowman.py` is never imported: nothing in `src/` calls it, and this module re-derives
`K_T(B)` fresh rather than reusing its (differently-parameterized) fin-slope formula.

**Scope, restated from the architecture doc's own table (§8):**

- Body-component slope (3.19 at `sin a/a -> 1`): `C_Na,i = 2*(A(l)-A(0))/A_ref`. The nose slope
  is **not** hard-wired `2.0` -- it is `2*(base_diameter/reference_diameter)**2`, which only
  equals `2.0` when the nose base meets the vehicle's reference diameter (trap 1 below).
- Transition slope (3.19, signed): `2*((aft_d/d_ref)**2 - (fore_d/d_ref)**2)` -- positive for a
  shoulder (aft > fore), negative for a boattail (aft < fore). New relative to `barrowman.py`.
- Exact per-component CP (3.28): `X_B = (l*A(l) - V)/(A(l)-A(0))`, `V` the component's own
  enclosed volume -- the nose's `V` comes from `shapes.enclosed_volume` (the real per-shape
  integral, not a cone-only approximation); a transition's `V` is the closed-form frustum volume
  (derived below, cross-checked against the cylinder limit in this module's own test file).
- Fin CP (3.34), the trapezoidal mean-aerodynamic-chord form, offset from the fin's own root
  leading edge -- `X_t` is `fins.sweep_length` (see `_fin_cp_offset`'s docstring for why).
- Fin normal-force slope with compressibility (3.40), `beta = sqrt(1 - Ma**2)` -- the headline
  extension over classical (`beta=1`) Barrowman. See "The Ma>=1 judgment call" below.
- Multi-fin summation (3.53)'s collapsed `N/2` form and the (3.54) fin-fin interference lookup.
- Fin-body interference (3.56), `K_T(B) = 1 + r_t/(s+r_t)` -- re-implemented fresh (module
  docstring above), not imported from `barrowman.py`.
- Component sum (3.29): slope-weighted mean station, unchanged in form.

**Out of scope, deliberately**: Galejs body lift (3.26/3.27), the `sin a/a` factor itself (this
module already sits at its `alpha->0` limit), the `K_2`/`K_3` terms of supersonic (3.41), the
fin-CP Mach shift above `Ma~=0.5` (3.35/3.36 -- no validated Mach range covers it, per the
architecture doc's own note), and every alpha-dependent term generally.

**Trap 1 (nose slope).** `A(l)` at the nose's own base is `pi/4*base_diameter**2`, not
`pi/4*reference_diameter**2` -- a nose base narrower than the vehicle's reference diameter (legal
geometry, `config/geometry.py`'s own `NoseCone` docstring) gives a slope below `2.0`, e.g. a nose
with `base_diameter=0.08` against `reference_diameter=0.103` gives `2*(0.08/0.103)**2 ~= 1.207`,
not `2.0`. `_nose_term` computes this from the component's own fields on every call; there is no
cone-only shortcut here the way `barrowman.py`'s `_NOSE_SLOPE = 2.0` constant is one.

**Trap 2 (no sign flip).** The thesis is already in this project's own rocketry sign convention
(origin at the nose tip, positive x aft, positive transverse slope) -- `aerodynamics.tex` lines
210-220 and `openrocket-aero-proposal.md` §1 both confirm this. Every formula below is transcribed
as the thesis states it, with no negation "to match the code."

**Supersonic extension (DE-A2, decision D4; replaces RP-027's "Ma > 1 raises").** The fin slope
now covers `Ma <= MAX_MACH = 3`; `Ma` above that raises `ModelError` for the whole call (no
clamping, no extrapolation -- a user normal-force table must cover it instead). Three regions of
the single-fin slope:

- `Ma <= 1`: (3.40) as before (`beta = 0` at `Ma = 1` is finite).
- `Ma >= 1.5`: (3.41) at `alpha -> 0`, `(A_fin / A_ref) * 2 / sqrt(Ma**2 - 1)`.
- `1 < Ma < 1.5`: a straight line in `Ma` between the two end values. **This bridge is not the
  thesis's** (its transonic interpolation is not in the repository); it only keeps the slope
  continuous. The body terms are Mach-independent (3.19), and the fin CP offset (3.34) is kept at
  all Mach numbers (the thesis's Mach shift (3.35)/(3.36) stays out, as before).
"""

# Implements: eq:aero:cna-component
# Implements: eq:aero:cp-component
# Implements: eq:aero:cna-sum
# Implements: eq:aero:fin-cna
# Implements: eq:aero:fin-cp
# Implements: eq:aero:fin-cna-supersonic

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from rocket_physics.config.geometry import BodyTube, NoseCone, Transition, VehicleGeometry
from rocket_physics.errors import ModelError
from rocket_physics.models.aerodynamics.openrocket import shapes

# (3.54): fin-fin interference factor by total fin count. A plain lookup, not a formula -- the
# thesis gives it as a table (architecture §8's own restatement).
_FIN_FIN_INTERFERENCE: dict[int, float] = {5: 0.948, 6: 0.913, 7: 0.854, 8: 0.810}
_FIN_FIN_INTERFERENCE_DEFAULT_LOW = 1.000  # N <= 4
_FIN_FIN_INTERFERENCE_DEFAULT_HIGH = 0.750  # N > 8

# Representation-slop tolerance only (not a physical claim), same reasoning as
# `config/geometry.py`'s `GEOMETRY_CONTINUITY_RTOL` / `base.py`'s `_STEP_RTOL`: a transition built
# with (numerically) equal fore/aft diameters contributes exactly zero slope by (3.19), and
# (3.28)'s own `A(l)-A(0)` denominator is then exactly the quantity that tolerance guards.
_DIAMETER_EQUALITY_RTOL = 1e-9

_BodyComponent = NoseCone | BodyTube | Transition

# Supersonic extension (DE-A2, decision D4): the build-up is valid up to Mach 3; from Mach 1.5 the
# fin slope is the supersonic (3.41) branch.
MAX_MACH = 3.0
SUPERSONIC_START_MACH = 1.5


@dataclass(frozen=True)
class ComponentNormalForce:
    """One body or fin-set component's contribution -- kept separate (not pre-summed) so the
    lift half of this stage is testable term-by-term against the user's own three LIFT MATLAB
    scripts (RP-031), which print per-component values (`CN_N` nose, `CN_T`/`CN_TT`
    transitions, `CN_alpha_F_rad` fins)."""

    name: str
    slope: np.ndarray  # C_Na,i(Ma), same shape as the `mach` normal_force_coefficients was given
    station: np.ndarray  # X_i(Ma), m aft of the nose tip, same shape as `slope`


@dataclass(frozen=True)
class NormalForceBreakdown:
    mach: np.ndarray
    components: tuple[ComponentNormalForce, ...]

    @property
    def c_z_alpha(self) -> np.ndarray:
        """(3.29)'s denominator -- actually the sum of every component's slope."""
        total = np.zeros_like(self.mach, dtype=float)
        for component in self.components:
            total = total + component.slope
        return total

    @property
    def x_cp(self) -> np.ndarray:
        """(3.29): the slope-weighted mean station. `0.0` where the total slope is exactly zero
        (not reachable for a schema-valid `VehicleGeometry` -- `fins.count >= 1` always
        contributes a strictly positive fin slope -- kept as a defensive fallback rather than
        propagating a `0/0` NaN, the same convention `barrowman.py`'s own zero-slope return
        uses)."""
        total_slope = self.c_z_alpha
        weighted = np.zeros_like(self.mach, dtype=float)
        for component in self.components:
            weighted = weighted + component.slope * component.station
        safe_total = np.where(total_slope == 0.0, 1.0, total_slope)
        return np.where(total_slope == 0.0, 0.0, weighted / safe_total)


def _area_of_diameter(diameter: float) -> float:
    return math.pi / 4.0 * diameter**2


def _frustum_volume(fore_diameter: float, aft_diameter: float, length: float) -> float:
    """Standard frustum-of-a-cone volume, `pi*h/12*(D1**2 + D1*D2 + D2**2)` in terms of
    diameters (equivalently `pi*h/3*(R1**2+R1*R2+R2**2)` in radii) -- (3.28)'s `V` for a
    transition component, since `shapes.py`'s quadrature only covers nose-like profiles
    (`r(0)=0`), not a frustum with two nonzero end radii. Reduces exactly to a cylinder's volume
    (`pi/4*D**2*h`) when `fore_diameter == aft_diameter` (this module's own test file checks
    this, plus the limit of `_transition_term`'s station as the two diameters converge)."""
    return (
        math.pi
        * length
        / 12.0
        * (fore_diameter**2 + fore_diameter * aft_diameter + aft_diameter**2)
    )


def _nose_term(nose: NoseCone, reference_diameter: float) -> tuple[float, float]:
    """(3.19)/(3.28) for the nose: `A(0)=0`, `A(l) = pi/4*base_diameter**2`. Returns `(slope,
    station)`, `station` measured aft of the nose tip (the nose's own local origin, so no offset
    is added here -- it already starts at `x=0`). See module docstring's "Trap 1"."""
    slope = 2.0 * (nose.base_diameter / reference_diameter) ** 2
    area_base = _area_of_diameter(nose.base_diameter)
    volume = shapes.enclosed_volume(
        nose.shape, nose.shape_parameter, nose.length, nose.base_diameter / 2.0
    )
    station = nose.length - volume / area_base
    return slope, station


def _tube_term(tube: BodyTube, start: float) -> tuple[float, float]:
    """A body tube's `A(l) == A(0)` exactly (constant diameter), so (3.19) gives `C_Na = 0`
    exactly (thesis p.23 -- a cylindrical section contributes nothing to lift). `station` is
    never consumed by `x_cp` (zero weight), but is filled with the component's own midpoint
    rather than a NaN -- not an arbitrary choice: it is the exact limit (3.28) converges to as a
    transition's two diameters approach each other (see `_transition_term`'s docstring and this
    module's degenerate-transition test)."""
    return 0.0, start + tube.length / 2.0


def _transition_term(
    transition: Transition, reference_diameter: float, start: float
) -> tuple[float, float]:
    """(3.19)/(3.28) for a transition, signed: positive for a shoulder (`aft_diameter >
    fore_diameter`), negative for a boattail. `V` is `_frustum_volume`. Degenerate case
    (`aft_diameter == fore_diameter`, schema-legal but neither a shoulder nor a boattail) gives
    `slope = 0.0` exactly and a station at the component's own midpoint -- the exact limit of the
    general formula as the two diameters converge (verified in this module's test file), the same
    fallback `_tube_term` uses for the same reason."""
    fore_d, aft_d = transition.fore_diameter, transition.aft_diameter
    slope = 2.0 * ((aft_d / reference_diameter) ** 2 - (fore_d / reference_diameter) ** 2)
    area_fore = _area_of_diameter(fore_d)
    area_aft = _area_of_diameter(aft_d)
    if math.isclose(aft_d, fore_d, rel_tol=_DIAMETER_EQUALITY_RTOL):
        return 0.0, start + transition.length / 2.0
    volume = _frustum_volume(fore_d, aft_d, transition.length)
    station_local = (transition.length * area_aft - volume) / (area_aft - area_fore)
    return slope, start + station_local


def _iter_named_body_components(
    geometry: VehicleGeometry,
) -> list[tuple[str, _BodyComponent]]:
    """Mirrors `VehicleGeometry.body_components`'s own ordering (nose tip to aft), paired with
    the field name each component came from -- `geometry.body_components` itself carries no
    names, and these names are exactly what RP-031's per-component cross-check (module
    docstring's `ComponentNormalForce` note) needs to line up against the MATLAB scripts' own
    `CN_N`/`CN_T`/`CN_TT` labels."""
    named: list[tuple[str, _BodyComponent]] = [
        ("nose", geometry.nose),
        ("forward_tube", geometry.forward_tube),
    ]
    if geometry.mid_transition is not None:
        named.append(("mid_transition", geometry.mid_transition))
    if geometry.aft_tube is not None:
        named.append(("aft_tube", geometry.aft_tube))
    if geometry.tail_transition is not None:
        named.append(("tail_transition", geometry.tail_transition))
    return named


def _fin_fin_interference_factor(fin_count: int) -> float:
    """(3.54)'s lookup table."""
    if fin_count <= 4:
        return _FIN_FIN_INTERFERENCE_DEFAULT_LOW
    if fin_count > 8:
        return _FIN_FIN_INTERFERENCE_DEFAULT_HIGH
    return _FIN_FIN_INTERFERENCE[fin_count]


def _fin_cp_offset(root_chord: float, tip_chord: float, sweep_length: float) -> float:
    """(3.34), the trapezoidal mean-aerodynamic-chord CP offset from the fin's own root leading
    edge. `X_t` ("midchord sweep distance" in the thesis's own words) is `fins.sweep_length`
    (the leading-edge sweep distance `config/geometry.py` already carries, the same quantity
    classical Barrowman's own closed-form fin-CP formula calls `X_r`) -- substituting it in
    makes (3.34)'s second term `(1/6)*(c_r**2+c_t**2+c_r*c_t)/(c_r+c_t)` algebraically identical
    to Barrowman's own `(1/6)*[c_r+c_t-c_r*c_t/(c_r+c_t)]` (expand the latter: `[(c_r+c_t)**2 -
    c_r*c_t]/(c_r+c_t) = [c_r**2+c_r*c_t+c_t**2]/(c_r+c_t)`), which is exactly what
    `openrocket-aero-proposal.md` §3.2 promises ("for a trapezoidal fin it reproduces Barrowman
    exactly") -- confirmed, not merely asserted, by this module's own test file."""
    term1 = (sweep_length / 3.0) * (root_chord + 2.0 * tip_chord) / (root_chord + tip_chord)
    term2 = (
        (1.0 / 6.0)
        * (root_chord**2 + tip_chord**2 + root_chord * tip_chord)
        / (root_chord + tip_chord)
    )
    return term1 + term2


def _single_fin_slope(
    semispan: float,
    fin_area: float,
    midchord_sweep_angle: float,
    reference_area: float,
    beta: np.ndarray,
) -> np.ndarray:
    """(3.40): `(C_Na)_1 = (2*pi*s**2/A_ref) / (1 + sqrt(1 + (beta*s**2/(A_fin*cos(Gamma_c)))
    **2))`. `beta` is vectorized over `Ma`; every other argument is a scalar (one fin set)."""
    radical = beta * semispan**2 / (fin_area * math.cos(midchord_sweep_angle))
    numerator = 2.0 * math.pi * semispan**2 / reference_area
    return numerator / (1.0 + np.sqrt(1.0 + radical**2))


def _single_fin_slope_supersonic(
    fin_area: float, reference_area: float, mach: np.ndarray
) -> np.ndarray:
    """(3.41)-(3.49) at `alpha -> 0`: `(C_Na)_1 = (A_fin / A_ref) K_1`, `K_1 = 2 / beta`,
    `beta = sqrt(Ma**2 - 1)`. The `K_2 alpha + K_3 alpha**2` terms vanish at the small-angle
    limit this module sits at."""
    beta = np.sqrt(mach**2 - 1.0)
    return (fin_area / reference_area) * 2.0 / beta


def _single_fin_slope_all_mach(geometry: VehicleGeometry, mach: np.ndarray) -> np.ndarray:
    """One fin's slope over the whole supported range `Ma <= MAX_MACH`: (3.40) up to `Ma = 1`,
    the supersonic (3.41) from `Ma = 1.5`, and a straight line in `Ma` between the two end values
    across the transonic gap. The bridge is this project's choice, not the thesis's (module
    docstring, "Supersonic extension")."""
    fins = geometry.fins

    def subsonic(m: np.ndarray) -> np.ndarray:
        return _single_fin_slope(
            fins.semispan,
            geometry.fin_area,
            geometry.midchord_sweep_angle,
            geometry.reference_area,
            np.sqrt(1.0 - np.minimum(m, 1.0) ** 2),
        )

    def supersonic(m: np.ndarray) -> np.ndarray:
        return _single_fin_slope_supersonic(
            geometry.fin_area, geometry.reference_area, np.maximum(m, SUPERSONIC_START_MACH)
        )

    at_one = subsonic(np.array(1.0))
    at_start = supersonic(np.array(SUPERSONIC_START_MACH))
    fraction = (mach - 1.0) / (SUPERSONIC_START_MACH - 1.0)
    bridge = at_one + (at_start - at_one) * fraction
    return np.where(
        mach <= 1.0,
        subsonic(mach),
        np.where(mach < SUPERSONIC_START_MACH, bridge, supersonic(mach)),
    )


def _fin_normal_force_slope(geometry: VehicleGeometry, mach: np.ndarray) -> np.ndarray:
    """The full fin-set slope: single fin (3.40) / (3.41) x (3.53)'s collapsed `N/2` x (3.54)'s
    interference factor x (3.56)'s `K_T(B)`. Raises `ModelError` if any element of `mach` exceeds
    `MAX_MACH` -- module docstring's "Supersonic extension"."""
    mach_a = np.asarray(mach, dtype=float)
    if np.any(mach_a > MAX_MACH):
        bad = mach_a[mach_a > MAX_MACH]
        raise ModelError(
            f"normal_force_coefficients: the build-up covers Ma <= {MAX_MACH}; got Ma = {bad!r}. "
            "Give a normal-force table (CFD or other data) that covers the flight's Mach number."
        )
    fins = geometry.fins
    single_fin = _single_fin_slope_all_mach(geometry, mach_a)
    collapsed = single_fin * (fins.count / 2.0)
    interference = _fin_fin_interference_factor(fins.count)
    r_t = geometry.fin_root_radius
    k_tb = 1.0 + r_t / (fins.semispan + r_t)
    return collapsed * interference * k_tb


def _fin_station(geometry: VehicleGeometry) -> float:
    fins = geometry.fins
    offset = _fin_cp_offset(fins.root_chord, fins.tip_chord, fins.sweep_length)
    return fins.station + offset


BodyTerms = tuple[tuple[str, float, float], ...]  # (name, slope, station) of each body component


def body_normal_terms(geometry: VehicleGeometry) -> BodyTerms:
    """The body components' `(name, slope, station)`. They do not depend on Mach, so a caller that
    asks for many Mach numbers computes them once (they hold the `quad` integrals) and passes them
    to `normal_force_coefficients`."""
    reference_diameter = geometry.reference_diameter
    terms = []
    position = 0.0
    for name, component in _iter_named_body_components(geometry):
        if isinstance(component, NoseCone):
            slope, station = _nose_term(component, reference_diameter)
        elif isinstance(component, BodyTube):
            slope, station = _tube_term(component, position)
        else:
            slope, station = _transition_term(component, reference_diameter, position)
        terms.append((name, slope, station))
        position += component.length
    return tuple(terms)


def normal_force_coefficients(
    geometry: VehicleGeometry, mach: np.ndarray, body_terms: BodyTerms | None = None
) -> NormalForceBreakdown:
    """The public entry point (architecture §8's own return shape): one `ComponentNormalForce`
    per body component present on `geometry` plus one for the fin set, and the two `(3.29)`
    aggregates as properties of the returned `NormalForceBreakdown`. See the module docstring for
    everything this does and does not model, and "The Ma>=1 judgment call" for what happens if
    `mach` contains a supersonic value. `body_terms` (`body_normal_terms(geometry)`) skips the
    Mach-independent body integrals when given."""
    mach_a = np.asarray(mach, dtype=float)
    if not np.all(np.isfinite(mach_a)) or np.any(mach_a < 0.0):
        raise ModelError(
            f"normal_force_coefficients: the Mach number must be finite and not negative; "
            f"got {mach_a!r}"
        )
    if body_terms is None:
        body_terms = body_normal_terms(geometry)
    components = [
        ComponentNormalForce(
            name=name, slope=np.full_like(mach_a, slope), station=np.full_like(mach_a, station)
        )
        for name, slope, station in body_terms
    ]

    fin_slope = _fin_normal_force_slope(geometry, mach_a)
    fin_station = np.full_like(mach_a, _fin_station(geometry))
    components.append(ComponentNormalForce(name="fins", slope=fin_slope, station=fin_station))

    return NormalForceBreakdown(mach=mach_a, components=tuple(components))
