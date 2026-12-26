"""`models/aerodynamics/openrocket/normal_force.py` (RP-027, OpenRocket-aerodynamics stage, §8, and
`architecture-alpha-drag.md`, AD-2..AD-4): normal-force slope, centre of pressure and the
normal force at angle of attack.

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
- Fin CP (3.34): the trapezoidal mean-aerodynamic-chord form, `x_LE + c_MAC p(Ma)` with the true
  MAC `c_MAC = 2/3 (c_r^2 + c_r c_t + c_t^2)/(c_r + c_t)` and the Mach shift `p(Ma)` of (3.35)/
  (3.36) as OpenRocket's current code does it (`fin_cp_fraction`); `X_t` is `fins.sweep_length`.
- Fin normal-force slope: (3.40) with `beta = sqrt(1 - Ma**2)` up to Mach 0.9, the Busemann
  expansion `K1 + K2 alpha + K3 alpha**2` (3.41-3.49, closed form) from Mach 1.5, and
  OpenRocket's quartic between them (`fin_slope_terms`).
- Multi-fin summation (3.53)'s collapsed `N/2` form and the (3.54) fin-fin interference lookup.
- Fin-body interference (3.56), `K_T(B) = 1 + r_t/(s+r_t)` -- re-implemented fresh (module
  docstring above), not imported from `barrowman.py`.
- Component sum (3.29): slope-weighted mean station, unchanged in form (the `alpha -> 0` limit).
- The normal force at an angle of attack (`normal_force_at_alpha`, OpenRocket's build-up, 5.2 of
  the alpha-drag architecture): potential body lift `C_Na,i sin(alpha)`, Galejs body lift
  `K A_plan/A_ref sin(alpha)**2` of every body component (tubes included) at its planform
  centroid, and the fins `S_F(Ma, alpha_f) alpha_f` with a stall at 20 degrees.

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

**Mach range (DE-A2, decision D4).** The fin slope covers `Ma <= MAX_MACH = 3`; `Ma` above that
raises `ModelError` for the whole call (no clamping, no extrapolation -- a user normal-force table
must cover it instead).

**Where this differs from OpenRocket, on purpose.** `K1..K3` are evaluated in closed form
(OpenRocket interpolates a 0.1-Mach table, up to 5.5 % off in `K3` near Mach 1.5); the fin normal
force above 160 degrees uses `min(alpha, pi - alpha, 20 deg)` (zero at 180 degrees).
"""

# Implements: eq:aero:cna-component
# Implements: eq:aero:cp-component
# Implements: eq:aero:cna-sum
# Implements: eq:aero:fin-cna
# Implements: eq:aero:fin-cp
# Implements: eq:aero:fin-cna-supersonic
# Implements: eq:aero:busemann
# Implements: eq:aero:fin-cna-transonic
# Implements: eq:aero:fin-cp-mach
# Implements: eq:aero:body-lift
# Implements: eq:aero:normal-force-alpha

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.integrate import quad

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

#: The build-up is valid up to Mach 3 (DE-A2, decision D4).
MAX_MACH = 3.0
#: Mach where the transonic quartic starts (the subsonic fin slope ends) and where it ends (the
#: Busemann slope starts), `FinSetCalc.CNA_SUBSONIC` / `CNA_SUPERSONIC`.
SUBSONIC_END_MACH = 0.9
SUPERSONIC_START_MACH = 1.5
#: Fin stall angle, `FinSetCalc.STALL_ANGLE`.
FIN_STALL_ANGLE = math.radians(20.0)
_GAMMA = 1.4  # ratio of specific heats in the Busemann coefficients
#: Galejs body-lift constant (thesis 3.26), `SymmetricComponentCalc.BODY_LIFT_K`.
BODY_LIFT_K = 1.1
#: Below this Mach, past 45 degrees, OpenRocket scales the body lift down by mu = (Ma/0.05)^2
#: (apogee turnover guard, `SymmetricComponentCalc`). Kept as OpenRocket has it (most-precise /
#: OpenRocket-conformant choice): the test is on the raw angle, so mu switches on at 45 degrees and
#: not at 135, hence C_N has a step at 45 degrees for Ma < 0.05 (Ma 0: 16.97 -> 3.74 for rocket U)
#: and C_N(pi - alpha) = C_N(alpha) holds only for Ma >= 0.05. Continuous in Mach (mu = 1 at 0.05).
_GALEJS_GUARD_MACH = 0.05
_QUARTER_PI = math.pi / 4.0

# The fin CP (3.35)/(3.36) as OpenRocket's `RocketComponentCalc` has it.
_CP_QUARTER = 0.25
_CP_MACH_START = 0.5
_CP_MACH_END = 2.0
_CP_OFFSET = 0.67  # Fleeman's rounded 2/3
_CP_VALID_FROM = 1.0  # the empirical expression holds for A*beta >= 1
_CP_BRIDGE_START = (_CP_OFFSET - _CP_QUARTER) / (1.0 - 2.0 * _CP_QUARTER)  # 0.84
_CP_MONOTONE_SLOPE_RATIO = 5.0 / 3.0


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
    """The `alpha -> 0` build-up. `fin_cp_shift` names the branch of the fin CP curve this geometry
    takes (`fin_cp_branch`)."""

    mach: np.ndarray
    components: tuple[ComponentNormalForce, ...]
    fin_cp_shift: str = ""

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


# -- the fin centre of pressure (3.34)-(3.36) ---------------------------------------------------


def _fin_chord_terms(
    root_chord: float, tip_chord: float, sweep_length: float
) -> tuple[float, float]:
    """`(x_LE, c_MAC)` of a trapezoidal fin, both from the fin's own root leading edge.
    `x_LE = (X_t/3)(c_r + 2 c_t)/(c_r + c_t)` is the first term of (3.34) and `c_MAC = 2/3 (c_r**2
    + c_r c_t + c_t**2)/(c_r + c_t)` the true mean aerodynamic chord (NOT `(c_r + c_t)/2`). `X_t`
    is `fins.sweep_length` (the leading-edge sweep distance `config/geometry.py` carries, the same
    quantity classical Barrowman's own closed-form fin-CP formula calls `X_r`). At the quarter
    chord `x_LE + c_MAC/4` is (3.34) exactly and reproduces Barrowman's closed form (module test
    file), which `openrocket-aero-proposal.md` §3.2 promises."""
    x_le = (sweep_length / 3.0) * (root_chord + 2.0 * tip_chord) / (root_chord + tip_chord)
    c_mac = (
        (2.0 / 3.0)
        * (root_chord**2 + root_chord * tip_chord + tip_chord**2)
        / (root_chord + tip_chord)
    )
    return x_le, c_mac


def _fin_aspect_ratio(geometry: VehicleGeometry) -> float:
    return 2.0 * geometry.fins.semispan**2 / geometry.fin_area


def _supersonic_cp(x: float | np.ndarray) -> np.ndarray:
    """The empirical supersonic CP fraction `(x - 0.67)/(2 x - 1)`, `x = A beta` (3.35), in the
    regularised form of OpenRocket's `supersonicCPPos`: the quarter chord for `x <= 0.84`, a cubic
    Hermite bridge (zero slope at 0.84, the empirical value and slope at 1) up to `x = 1` -- it
    removes the pole of the expression at `x = 1/2`."""
    x = np.asarray(x, dtype=float)
    width = _CP_VALID_FROM - _CP_BRIDGE_START
    t = np.clip((x - _CP_BRIDGE_START) / width, 0.0, 1.0)
    position = (_CP_VALID_FROM - _CP_OFFSET) / (2.0 * _CP_VALID_FROM - 1.0)
    gradient = (2.0 * _CP_OFFSET - 1.0) / (2.0 * _CP_VALID_FROM - 1.0) ** 2
    bridge = (
        (2 * t**3 - 3 * t**2 + 1) * _CP_QUARTER
        + (-2 * t**3 + 3 * t**2) * position
        + (t**3 - t**2) * width * gradient
    )
    safe = np.where(x >= _CP_VALID_FROM, x, 1.0)
    empirical = (safe - _CP_OFFSET) / (2.0 * safe - 1.0)
    return np.where(x >= _CP_VALID_FROM, empirical, np.where(x <= _CP_BRIDGE_START, 0.25, bridge))


def _supersonic_cp_gradient(x: float) -> float:
    """`d(_supersonic_cp)/dx` at a scalar `x` (OpenRocket's `supersonicCPGradient`)."""
    if x <= _CP_BRIDGE_START:
        return 0.0
    if x >= _CP_VALID_FROM:
        return (2.0 * _CP_OFFSET - 1.0) / (2.0 * x - 1.0) ** 2
    width = _CP_VALID_FROM - _CP_BRIDGE_START
    t = (x - _CP_BRIDGE_START) / width
    position = (_CP_VALID_FROM - _CP_OFFSET) / (2.0 * _CP_VALID_FROM - 1.0)
    gradient = (2.0 * _CP_OFFSET - 1.0) / (2.0 * _CP_VALID_FROM - 1.0) ** 2
    start_grad = 6 * t**2 - 6 * t
    return (start_grad * _CP_QUARTER - start_grad * position) / width + (
        3 * t**2 - 2 * t
    ) * gradient


@dataclass(frozen=True)
class _CpCurve:
    """The per-geometry numbers of `p(Ma)`: `A` and the quintic's `delta`, `sigma`."""

    aspect: float
    delta: float
    sigma: float

    @property
    def branch(self) -> str:
        if self.delta <= 0.0:
            return "constant below Mach 2 (no shift: aspect ratio too low)"
        if self.sigma <= _CP_MONOTONE_SLOPE_RATIO * self.delta:
            return "thesis quintic"
        return "monotone power form"


def _cp_curve(geometry: VehicleGeometry) -> _CpCurve:
    aspect = _fin_aspect_ratio(geometry)
    x_end = aspect * math.sqrt(_CP_MACH_END**2 - 1.0)
    delta = float(_supersonic_cp(x_end)) - _CP_QUARTER
    sigma = x_end * _supersonic_cp_gradient(x_end)
    return _CpCurve(aspect, delta, sigma)


def fin_cp_branch(geometry: VehicleGeometry) -> str:
    """Which form of the CP curve between Mach 0.5 and 2 this geometry takes."""
    return _cp_curve(geometry).branch


def fin_cp_fraction(geometry: VehicleGeometry, mach: np.ndarray) -> np.ndarray:
    """`p(Ma)`: the fin CP as a fraction of the MAC behind its leading edge (3.35)-(3.36),
    OpenRocket's `calculateCPPos`: `0.25` for `Ma <= 0.5`, the regularised empirical expression at
    `A beta` for `Ma >= 2`, and between them the thesis quintic (zero slope at 0.5; value, slope
    and zero second and third derivative matching at 2), replaced by a monotone power form of its
    limiting quintic when the end slope is too steep for the quintic to stay monotone, and by the
    constant quarter chord when the end value does not exceed it.

    Implements: eq:aero:fin-cp-mach
    """
    m = np.asarray(mach, dtype=float)
    curve = _cp_curve(geometry)
    beta = np.sqrt(np.maximum(m**2 - 1.0, 0.0))
    supersonic = _supersonic_cp(curve.aspect * beta)
    t = np.clip((m - _CP_MACH_START) / (_CP_MACH_END - _CP_MACH_START), 0.0, 1.0)
    delta, sigma = curve.delta, curve.sigma
    if delta <= 0.0:
        between = np.full_like(m, _CP_QUARTER)
    elif sigma <= _CP_MONOTONE_SLOPE_RATIO * delta:
        between = (
            _CP_QUARTER
            + (10 * delta - 6 * sigma) * t**2
            + (-20 * delta + 14 * sigma) * t**3
            + (15 * delta - 11 * sigma) * t**4
            + (3 * sigma - 4 * delta) * t**5
        )
    else:
        limiting = t**3 * (10.0 / 3.0 - (10.0 / 3.0) * t + t**2)
        between = _CP_QUARTER + delta * limiting ** (sigma / (_CP_MONOTONE_SLOPE_RATIO * delta))
    return np.where(
        m <= _CP_MACH_START, _CP_QUARTER, np.where(m >= _CP_MACH_END, supersonic, between)
    )


def fin_station(geometry: VehicleGeometry, mach: np.ndarray) -> np.ndarray:
    """`X_F(Ma)`: the fin centre of pressure, m aft of the nose tip: the root leading edge plus
    `x_LE + c_MAC p(Ma)`."""
    fins = geometry.fins
    x_le, c_mac = _fin_chord_terms(fins.root_chord, fins.tip_chord, fins.sweep_length)
    return fins.station + x_le + c_mac * fin_cp_fraction(geometry, mach)


# -- the fin slope: (3.40), Busemann (3.41-3.49), the transonic quartic ---------------------------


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


def busemann_coefficients(mach: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """`(K1, K2, K3)` of Busemann's third-order theory (3.42-3.44), `gamma = 1.4`, `B = sqrt(Ma**2
    - 1)`, in closed form; `Ma > 1`.

    Implements: eq:aero:busemann
    """
    m = np.asarray(mach, dtype=float)
    b2 = m**2 - 1.0
    b = np.sqrt(b2)
    g = _GAMMA
    k1 = 2.0 / b
    k2 = ((g + 1.0) * m**4 - 4.0 * b2) / (4.0 * b2**2)
    k3 = (
        (g + 1.0) * m**8 + (2.0 * g**2 - 7.0 * g - 5.0) * m**6 + 10.0 * (g + 1.0) * m**4 + 8.0
    ) / (6.0 * b**7)
    return k1, k2, k3


def _quartic_bridge(geometry: VehicleGeometry) -> tuple[np.ndarray, np.ndarray]:
    """The transonic quartic `P(Ma)` of a single fin over `[0.9, 1.5]`, as two polynomial
    coefficient vectors in `x = Ma - 0.9` (ascending powers): `P_0`, the bridge to
    `(A_fin/A_ref) K1(1.5)`, and the Hermite basis `h` (value 1 at 1.5, the other four conditions
    zero). `P` is linear in its data, so for the Busemann end value `A (K1 + K2 a + K3 a**2)` the
    bridge is `P_0 + A (K2 a + K3 a**2) h`. Conditions (OpenRocket's `PolyInterpolator`): `P(0.9)`,
    `P'(0.9)` of (3.40), `P''(0.9) = 0`, `P(1.5)` and `P'(1.5) = dK1/dMa (A_fin/A_ref)`."""
    fins = geometry.fins
    area, ref = geometry.fin_area, geometry.reference_area
    cos_gamma = math.cos(geometry.midchord_sweep_angle)
    ratio = area / ref
    m0, m1 = SUBSONIC_END_MACH, SUPERSONIC_START_MACH
    root = math.sqrt(1.0 + (1.0 - m0**2) * (fins.semispan**2 / (area * cos_gamma)) ** 2)
    sub_value = 2.0 * math.pi * fins.semispan**2 / ref / (1.0 + root)
    sub_slope = (
        2.0
        * m0
        * math.pi
        * fins.semispan**6
        / ((area * cos_gamma) ** 2 * ref * root * (1.0 + root) ** 2)
    )
    super_slope = -ratio * 2.0 * m1 / (m1**2 - 1.0) ** 1.5
    width = m1 - m0
    matrix = np.array(
        [
            [1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 2.0, 0.0, 0.0],
            [1.0, width, width**2, width**3, width**4],
            [0.0, 1.0, 2 * width, 3 * width**2, 4 * width**3],
        ]
    )
    k1_end = float(busemann_coefficients(np.array(m1))[0])
    rhs = np.array(
        [
            [sub_value, 0.0],
            [sub_slope, 0.0],
            [0.0, 0.0],
            [ratio * k1_end, 1.0],
            [super_slope, 0.0],
        ]
    )
    solved = np.linalg.solve(matrix, rhs)
    return solved[:, 0], solved[:, 1]


def _horner(coefficients: np.ndarray, x: np.ndarray) -> np.ndarray:
    result = np.zeros_like(x)
    for c in coefficients[::-1]:
        result = result * x + c
    return result


def _fin_set_factor(geometry: VehicleGeometry, single: np.ndarray) -> np.ndarray:
    """A single-fin quantity to the fin set: (3.53)'s collapsed `N/2` x (3.54) x (3.56)'s `K_T`,
    applied in this order (it is linear, so every Mach curve takes the same factor)."""
    fins = geometry.fins
    collapsed = single * (fins.count / 2.0)
    interference = _fin_fin_interference_factor(fins.count)
    r_t = geometry.fin_root_radius
    k_tb = 1.0 + r_t / (fins.semispan + r_t)
    return collapsed * interference * k_tb


def _refuse_beyond_max_mach(mach: np.ndarray) -> None:
    if np.any(mach > MAX_MACH):
        bad = mach[mach > MAX_MACH]
        raise ModelError(
            f"normal_force_coefficients: the build-up covers Ma <= {MAX_MACH}; got Ma = {bad!r}. "
            "Give a normal-force table (CFD or other data) that covers the flight's Mach number."
        )


def fin_slope_terms(
    geometry: VehicleGeometry, mach: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The fin-set normal-force slope as `S_F = s0 + s1 alpha_f + s2 alpha_f**2` (per rad), each
    term over `mach`: (3.40) below Mach 0.9 (`s1 = s2 = 0`), the Busemann `K1 + K2 a + K3 a**2`
    from Mach 1.5, OpenRocket's quartic between them. All include `N/2`, (3.54) and `K_T(B)`.
    Raises `ModelError` for `Ma > MAX_MACH`.

    Implements: eq:aero:fin-cna
    Implements: eq:aero:fin-cna-supersonic
    Implements: eq:aero:fin-cna-transonic
    """
    m = np.asarray(mach, dtype=float)
    _refuse_beyond_max_mach(m)
    fins = geometry.fins
    ratio = geometry.fin_area / geometry.reference_area
    subsonic = _single_fin_slope(
        fins.semispan,
        geometry.fin_area,
        geometry.midchord_sweep_angle,
        geometry.reference_area,
        np.sqrt(1.0 - np.minimum(m, SUBSONIC_END_MACH) ** 2),
    )
    k1, k2, k3 = busemann_coefficients(np.maximum(m, SUPERSONIC_START_MACH))
    _, k2_end, k3_end = busemann_coefficients(np.array(SUPERSONIC_START_MACH))
    bridge_zero, bridge_h = _quartic_bridge(geometry)
    x = np.clip(m - SUBSONIC_END_MACH, 0.0, SUPERSONIC_START_MACH - SUBSONIC_END_MACH)
    p0, h = _horner(bridge_zero, x), _horner(bridge_h, x)

    below = m <= SUBSONIC_END_MACH
    above = m >= SUPERSONIC_START_MACH
    s0 = np.where(below, subsonic, np.where(above, ratio * k1, p0))
    s1 = np.where(below, 0.0, np.where(above, ratio * k2, ratio * float(k2_end) * h))
    s2 = np.where(below, 0.0, np.where(above, ratio * k3, ratio * float(k3_end) * h))
    return (
        _fin_set_factor(geometry, s0),
        _fin_set_factor(geometry, s1),
        _fin_set_factor(geometry, s2),
    )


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
    """The `alpha -> 0` entry point (architecture §8's own return shape): one `ComponentNormalForce`
    per body component present on `geometry` plus one for the fin set, and the two `(3.29)`
    aggregates as properties of the returned `NormalForceBreakdown`. See the module docstring for
    everything this does and does not model. `body_terms` (`body_normal_terms(geometry)`) skips the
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

    fin_slope = fin_slope_terms(geometry, mach_a)[0]
    components.append(
        ComponentNormalForce(name="fins", slope=fin_slope, station=fin_station(geometry, mach_a))
    )
    return NormalForceBreakdown(
        mach=mach_a, components=tuple(components), fin_cp_shift=fin_cp_branch(geometry)
    )


# -- the normal force at an angle of attack (AD-4) ------------------------------------------------

BodyLiftTerms = tuple[tuple[str, float, float], ...]  # (name, A_plan / A_ref, X_plan) per component


def _nose_planform(nose: NoseCone) -> tuple[float, float]:
    """`(A_plan, X_plan)` of the nose: `A_plan = 2 integral r dx`, `X_plan` the centroid
    `integral x r dx / integral r dx` (quadrature of `shapes.radius_at`, as `shapes` does)."""
    base_radius = nose.base_diameter / 2.0

    def radius(x: float) -> float:
        return shapes.radius_at(nose.shape, nose.shape_parameter, nose.length, base_radius, x)

    half_area, _ = quad(radius, 0.0, nose.length)
    moment, _ = quad(lambda x: x * radius(x), 0.0, nose.length)
    return 2.0 * half_area, moment / half_area


def body_lift_terms(geometry: VehicleGeometry) -> BodyLiftTerms:
    """Galejs body lift per body component (tubes included): `(name, A_plan/A_ref, X_plan)`,
    `A_plan = integral 2 r dx` and `X_plan` its centroid (m aft of the nose tip). Closed forms for
    a tube (`d L` at mid-length) and a transition (frustum `(d1 + d2) L / 2` at `start + L (d1 +
    2 d2) / (3 (d1 + d2))`); quadrature for the nose. Mach-independent, computed once.

    Implements: eq:aero:body-lift
    """
    reference_area = geometry.reference_area
    terms = []
    position = 0.0
    for name, component in _iter_named_body_components(geometry):
        if isinstance(component, NoseCone):
            area, centroid = _nose_planform(component)
            centroid_station = centroid
        elif isinstance(component, BodyTube):
            area = component.diameter * component.length
            centroid_station = position + component.length / 2.0
        else:
            d1, d2 = component.fore_diameter, component.aft_diameter
            area = (d1 + d2) * component.length / 2.0
            centroid_station = position + component.length * (d1 + 2.0 * d2) / (3.0 * (d1 + d2))
        terms.append((name, area / reference_area, centroid_station))
        position += component.length
    return tuple(terms)


@dataclass(frozen=True)
class AlphaModel:
    """The Mach-independent scalars of the normal-force build-up: `S_b = sum C_Na,i` and `M_b =
    sum C_Na,i X_i` of the potential body lift, `G = K sum A_plan,i/A_ref` and `M_g = K sum
    (A_plan,i/A_ref) X_plan,i` of the Galejs body lift."""

    body_slope: float
    body_moment: float
    lift_area: float
    lift_moment: float

    @classmethod
    def from_terms(cls, body_terms: BodyTerms, lift_terms: BodyLiftTerms) -> AlphaModel:
        return cls(
            body_slope=sum(slope for _, slope, _ in body_terms),
            body_moment=sum(slope * station for _, slope, station in body_terms),
            lift_area=BODY_LIFT_K * sum(ratio for _, ratio, _ in lift_terms),
            lift_moment=BODY_LIFT_K * sum(ratio * x for _, ratio, x in lift_terms),
        )

    @classmethod
    def of(cls, geometry: VehicleGeometry) -> AlphaModel:
        return cls.from_terms(body_normal_terms(geometry), body_lift_terms(geometry))


def combine_normal_force(
    model: AlphaModel,
    mach: np.ndarray,
    alpha_t: np.ndarray,
    s0: np.ndarray,
    s1: np.ndarray,
    s2: np.ndarray,
    x_fin: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """`(C_N, x_cp)` at `alpha_t` in `[0, pi]` from the fin curves `s0, s1, s2, X_F` taken at
    `mach` (both the exact and the tabulated path call this):

        C_N  = S_b sin(a) + mu G sin(a)**2 + S_F(alpha_f) alpha_f
        alpha_f = min(a, pi - a, 20 deg)
        x_cp = (M_b sin(a) + mu M_g sin(a)**2 + S_F alpha_f X_F) / C_N

    `sin(a)` is taken on `min(a, pi - a)`, so `C_N` is symmetric about 90 degrees (for Ma >= 0.05;
    below it the Galejs apogee guard `mu` acts on the raw angle, only past 45 degrees, see
    `_GALEJS_GUARD_MACH`) and zero at 0 and `pi`; there `x_cp` is its `alpha -> 0` limit (the
    slope-weighted mean of 3.29), the same limit `normal_slope` returns.

    Implements: eq:aero:normal-force-alpha
    """
    folded = np.minimum(alpha_t, math.pi - alpha_t)
    sin_a = np.sin(folded)
    alpha_f = np.minimum(folded, FIN_STALL_ANGLE)
    mu = np.where(
        (mach < _GALEJS_GUARD_MACH) & (alpha_t > math.pi / 4.0),
        (mach / _GALEJS_GUARD_MACH) ** 2,
        1.0,
    )
    fin_slope = s0 + s1 * alpha_f + s2 * alpha_f**2
    fin_force = fin_slope * alpha_f
    c_n = model.body_slope * sin_a + mu * model.lift_area * sin_a**2 + fin_force
    moment = model.body_moment * sin_a + mu * model.lift_moment * sin_a**2 + fin_force * x_fin
    limit = (model.body_moment + s0 * x_fin) / (model.body_slope + s0)
    scale = model.body_slope + s0
    regular = c_n > 1e-12 * scale
    x_cp = np.where(regular, moment / np.where(regular, c_n, 1.0), limit)
    return c_n, x_cp


def combine_normal_force_float(
    model: AlphaModel,
    mach: float,
    alpha_t: float,
    s0: float,
    s1: float,
    s2: float,
    x_fin: float,
) -> tuple[float, float]:
    """`combine_normal_force` on Python floats (the fast planar step calls it per stage; plain
    `math` is much cheaper than a one-element numpy evaluation). Same formulas, same result."""
    folded = min(alpha_t, math.pi - alpha_t)
    sin_a = math.sin(folded)
    alpha_f = min(folded, FIN_STALL_ANGLE)
    mu = (
        (mach / _GALEJS_GUARD_MACH) ** 2
        if (mach < _GALEJS_GUARD_MACH and alpha_t > _QUARTER_PI)
        else 1.0
    )
    fin_force = (s0 + s1 * alpha_f + s2 * alpha_f**2) * alpha_f
    c_n = model.body_slope * sin_a + mu * model.lift_area * sin_a**2 + fin_force
    scale = model.body_slope + s0
    if c_n > 1e-12 * scale:
        moment = model.body_moment * sin_a + mu * model.lift_moment * sin_a**2 + fin_force * x_fin
        return c_n, moment / c_n
    return c_n, (model.body_moment + s0 * x_fin) / scale


def normal_force_at_alpha(
    geometry: VehicleGeometry,
    mach: np.ndarray,
    alpha_t: np.ndarray,
    model: AlphaModel | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """The exact `(C_N, x_cp)` at `(Ma, alpha_t)` (module docstring; the oracle of the tabulated
    `BuildupLiftingAero.normal_force`). `alpha_t` in `[0, pi]`; raises `ModelError` for a Mach
    number the build-up does not cover."""
    mach_a, alpha_a = np.broadcast_arrays(
        np.asarray(mach, dtype=float), np.asarray(alpha_t, dtype=float)
    )
    if not np.all(np.isfinite(mach_a)) or np.any(mach_a < 0.0):
        raise ModelError(
            f"normal_force_at_alpha: the Mach number must be finite and not negative; "
            f"got {mach_a!r}"
        )
    if model is None:
        model = AlphaModel.of(geometry)
    s0, s1, s2 = fin_slope_terms(geometry, mach_a)
    return combine_normal_force(model, mach_a, alpha_a, s0, s1, s2, fin_station(geometry, mach_a))
