"""`VehicleGeometry` (RP-017, OpenRocket-aerodynamics stage, §7): the external-geometry model a
rocket is actually built from — nose, body tubes, transitions, fins, launch lug — replacing the
placeholder `Rocket.geometry: dict[str, float]` bag with a typed, validated shape.

**This is the authority for `reference_area`/`reference_diameter`/`total_length`.** Nothing in
the aerodynamics stage reads `Rocket.reference_area` directly once this lands — every later
ticket reads `geometry.reference_area` (and friends) instead. `Rocket` still *declares*
`reference_area`/`reference_diameter`/`length` (kept, mandatory, user-settable — §5.1's
JSON-round-trip rule and backwards compatibility both need them as plain fields, not derived
properties), but `rocket.py`'s own cross-check validator now rejects a declaration that disagrees
with what `geometry` implies. That cross-check is what fixes the "d_ref hardcoded ~10x off from
the true max-body-diameter" bug class found in the user's own MATLAB reference files during this
stage's discovery work.

Scope deliberately narrow for RP-017 — the first, schema-defining ticket of a 17-ticket stage:

- RP-018 built the wetted-area/volume quadrature for the five non-conical nose shapes (ogive,
  ellipsoid, power, parabolic, haack) in `models/aerodynamics/openrocket/shapes.py` — but
  `wetted_area_body` and `body_radius_at` below still use a plain right-circular-cone closed form
  for the nose *regardless of its declared `shape`*, deliberately, not as leftover scope: this
  module is **L0** (`tools/layers.py`'s `LAYER_OF_MODULE`) and `shapes.py` is **L1**
  (`models/`) — the downward-only import rule (`tests/test_layering.py`) forbids this module from
  importing it. Correct for `shape="conical"`, a documented approximation for the other five; a
  later L1-level consumer (`nose_wave.py`, `normal_force.py`, `buildup.py` — architecture §5.2)
  reads `nose`'s raw fields and calls `shapes.py` itself instead of trusting these two properties
  for anything beyond `shape="conical"`. Do not "fix" this by adding quadrature here, or by
  importing `shapes.py` here — see `dev/docs/rp018-notes.md`.
- Per-shape `shape_parameter` ranges (OpenRocket's own `kappa`/`n`/`k`/`C` conventions) are
  `SHAPE_PARAMETER_RANGES` below (RP-018) — a self-contained table, not an import from `shapes.py`
  (same L0/L1 reasoning as above).
- There is deliberately no `Transition.kind` field: shoulder vs boattail is *derived* from
  `aft_diameter` vs `fore_diameter`, never declared.
"""

# Implements: eq:aero:reference-area

from __future__ import annotations

import math
from typing import Literal

import pydantic

from rocket_physics.config._base import ConfigModel

NoseShape = Literal["conical", "ogive", "ellipsoid", "power", "parabolic", "haack"]
FinProfile = Literal["square", "rounded", "airfoil"]

# Tight on purpose (representation/round-trip slop only, not a physical claim) -- mirrors
# tests/tolerances.py's FLOAT_EPSILON family, but as a *relative* tolerance so continuity checks
# stay meaningful across vehicle scales from model rockets to large sounding rockets. Lives here
# (not tests/tolerances.py) because it gates production validation, not test assertions.
GEOMETRY_CONTINUITY_RTOL = 1e-9

# Absolute slop for matching a station/x-coordinate against a component-span boundary
# (`VehicleGeometry.body_radius_at`, the fin-station validator) -- same "representation slop,
# not physics" reasoning as GEOMETRY_CONTINUITY_RTOL, just absolute because x-coordinates can be
# legitimately zero (nose tip) where a relative tolerance degenerates.
_STATION_BOUNDARY_ATOL = 1e-9

# `Rocket`'s own cross-check validator (config/rocket.py) compares the declared
# reference_area/reference_diameter/length against what `geometry` implies at this tolerance.
# Deliberately tight: it exists to catch large real mismatches (the ~66%/10x discrepancies found
# during this stage's discovery work), not to allow rounding.
REFERENCE_CONSISTENCY_RTOL = 1e-6

# Per-shape shape_parameter range (rule 7; RP-018 replaces RP-017's generic [0, 1] placeholder):
# `conical` and `ellipsoid` ignore the parameter entirely (models/aerodynamics/openrocket/
# shapes.py's `_conical_radius_at`/`_ellipsoid_radius_at` both discard it) and are pinned to the
# single value 0.0 rather than left unconstrained -- RP-018's documented choice, made so a caller
# cannot pass a parameter that silently does nothing while looking meaningful. `ogive` (kappa),
# `power` (n), `parabolic` (k) and `haack` (C) keep the [0, 1] range RP-017 used generically,
# applied per-shape now instead of to every shape alike (`haack`'s `C` can go negative in some
# literature, but techdoc's LD-Haack/Von Karman case is `C=0` and nothing in techdoc demands
# negative C, so this stays at RP-017's original [0, 1] bound rather than widening it).
SHAPE_PARAMETER_RANGES: dict[NoseShape, tuple[float, float]] = {
    "conical": (0.0, 0.0),
    "ogive": (0.0, 1.0),
    "ellipsoid": (0.0, 0.0),
    "power": (0.0, 1.0),
    "parabolic": (0.0, 1.0),
    "haack": (0.0, 1.0),
}


def _validate_shape_parameter(shape: NoseShape, parameter: float) -> None:
    low, high = SHAPE_PARAMETER_RANGES[shape]
    if not (low <= parameter <= high):
        raise ValueError(
            f"shape_parameter={parameter!r} is out of range for shape={shape!r} "
            f"(valid range: [{low!r}, {high!r}])"
        )


class NoseCone(ConfigModel):
    """thesis (3.19)'s `A(l)` cross-section at the nose's base is `base_diameter`, which need
    NOT equal the vehicle's reference diameter -- a nose base can be narrower than the body it
    joins via a boat-tail-like step, though `VehicleGeometry`'s rule 1 requires it to match the
    immediately-following `forward_tube` exactly (a nose that doesn't meet its tube is a build
    error, not a legal step)."""

    length: float = pydantic.Field(gt=0.0)
    base_diameter: float = pydantic.Field(gt=0.0)
    shape: NoseShape
    # kappa (ogive) / n (power) / k (parabolic) / C (haack); mirrors OpenRocket's own `Shape`
    # enum + parameter rather than one enum variant per shape+parameter pair. Range depends on
    # `shape` (SHAPE_PARAMETER_RANGES) -- validated below, not at the field level.
    shape_parameter: float = 0.0
    # thesis (3.86)'s phi: 0 (default) = smooth tangential joint -> C_D,M=0 = 0, deliberately not
    # a missing default.
    joint_angle_deg: float = 0.0

    @pydantic.model_validator(mode="after")
    def _check_shape_parameter_range(self) -> NoseCone:
        _validate_shape_parameter(self.shape, self.shape_parameter)
        return self


class BodyTube(ConfigModel):
    length: float = pydantic.Field(gt=0.0)
    diameter: float = pydantic.Field(gt=0.0)


class Transition(ConfigModel):
    """Shoulder vs boattail is *derived*, never declared: `aft_diameter > fore_diameter` means
    shoulder, `aft_diameter < fore_diameter` means boattail. `shape`/`shape_parameter` are only
    consulted when this transition is a shoulder (a later ticket's concern)."""

    length: float = pydantic.Field(ge=0.0)
    fore_diameter: float = pydantic.Field(gt=0.0)
    aft_diameter: float = pydantic.Field(gt=0.0)
    shape: NoseShape = "conical"
    # Range depends on `shape` (SHAPE_PARAMETER_RANGES) -- validated below, not at the field
    # level; see NoseCone's own `shape_parameter` field for the full rationale.
    shape_parameter: float = 0.0

    @pydantic.model_validator(mode="after")
    def _check_shape_parameter_range(self) -> Transition:
        _validate_shape_parameter(self.shape, self.shape_parameter)
        return self


class FinSet(ConfigModel):
    count: int = pydantic.Field(ge=1)
    root_chord: float = pydantic.Field(gt=0.0)
    # Reverse-taper fins (tip_chord > root_chord) are legal -- deliberately NOT constrained
    # relative to root_chord (rule 5, RP-017).
    tip_chord: float = pydantic.Field(ge=0.0)
    semispan: float = pydantic.Field(gt=0.0)  # root to tip, not total span
    sweep_length: float = pydantic.Field(ge=0.0)
    thickness: float = pydantic.Field(gt=0.0)
    profile: FinProfile
    station: float = pydantic.Field(ge=0.0)  # root leading edge, m aft of the nose tip


class LaunchLug(ConfigModel):
    count: int = pydantic.Field(ge=1)  # rail buttons: one entry, count = number of buttons
    outer_diameter: float = pydantic.Field(gt=0.0)
    inner_diameter: float = pydantic.Field(default=0.0, ge=0.0)  # 0 = solid pin/button
    length: float = pydantic.Field(gt=0.0)

    @pydantic.model_validator(mode="after")
    def _check_inner_smaller_than_outer(self) -> LaunchLug:
        if self.inner_diameter >= self.outer_diameter:
            raise ValueError(
                f"launch_lug.inner_diameter={self.inner_diameter!r} must be smaller than "
                f"outer_diameter={self.outer_diameter!r}"
            )
        return self


_BodyComponent = NoseCone | BodyTube | Transition


def _aft_diameter(component: _BodyComponent) -> float:
    """The diameter where `component` meets whatever follows it."""
    if isinstance(component, NoseCone):
        return component.base_diameter
    if isinstance(component, BodyTube):
        return component.diameter
    return component.aft_diameter


def _isclose(a: float, b: float) -> bool:
    return math.isclose(a, b, rel_tol=GEOMETRY_CONTINUITY_RTOL)


def _cone_lateral_area(radius: float, length: float) -> float:
    """Right-circular-cone lateral surface area -- used for every nose shape regardless of its
    declared `shape` (module docstring: exact for `"conical"`, a documented approximation for
    the other five, kept deliberately rather than dispatching to `models/aerodynamics/
    openrocket/shapes.py`'s quadrature -- that module is L1, this one is L0)."""
    return math.pi * radius * math.sqrt(radius**2 + length**2)


def _tube_lateral_area(diameter: float, length: float) -> float:
    return math.pi * diameter * length


def _frustum_lateral_area(fore_diameter: float, aft_diameter: float, length: float) -> float:
    l_slant = math.sqrt(length**2 + ((fore_diameter - aft_diameter) / 2) ** 2)
    return math.pi * (fore_diameter + aft_diameter) / 2 * l_slant


class VehicleGeometry(ConfigModel):
    nose: NoseCone
    forward_tube: BodyTube
    mid_transition: Transition | None = None
    aft_tube: BodyTube | None = None
    tail_transition: Transition | None = None
    fins: FinSet
    launch_lug: LaunchLug | None = None
    # R_s, thesis Table 3.2 "aircraft mass-production paint".
    surface_roughness_m: float = 20e-6

    # -- validation (rules 1-4; rules 5-7 are field-level constraints above) -------------------

    @pydantic.model_validator(mode="after")
    def _check_nose_meets_forward_tube(self) -> VehicleGeometry:
        if not _isclose(self.nose.base_diameter, self.forward_tube.diameter):
            raise ValueError(
                f"nose.base_diameter={self.nose.base_diameter!r} does not match "
                f"forward_tube.diameter={self.forward_tube.diameter!r} -- the nose must meet "
                f"its tube exactly"
            )
        return self

    @pydantic.model_validator(mode="after")
    def _check_transition_continuity(self) -> VehicleGeometry:
        if self.mid_transition is not None:
            if not _isclose(self.mid_transition.fore_diameter, self.forward_tube.diameter):
                raise ValueError(
                    f"mid_transition.fore_diameter={self.mid_transition.fore_diameter!r} does "
                    f"not match forward_tube.diameter={self.forward_tube.diameter!r}"
                )
            if self.aft_tube is not None and not _isclose(
                self.aft_tube.diameter, self.mid_transition.aft_diameter
            ):
                raise ValueError(
                    f"aft_tube.diameter={self.aft_tube.diameter!r} does not match "
                    f"mid_transition.aft_diameter={self.mid_transition.aft_diameter!r}"
                )
        if self.tail_transition is not None:
            preceding = self.aft_tube or self.mid_transition or self.forward_tube
            preceding_diameter = _aft_diameter(preceding)
            fore = self.tail_transition.fore_diameter
            # Deliberately NOT a full continuity check (rearward step-down is legal, RP-025's
            # own drag term later) -- only a *forward*-facing step (fore larger than what
            # precedes it) is rejected here.
            if fore > preceding_diameter and not _isclose(fore, preceding_diameter):
                raise ValueError(
                    f"tail_transition.fore_diameter={fore!r} is larger than the preceding "
                    f"component's diameter={preceding_diameter!r} -- a forward-facing step is "
                    f"not legal geometry (a rearward step-down is fine)"
                )
        return self

    @pydantic.model_validator(mode="after")
    def _check_slot_coherence(self) -> VehicleGeometry:
        if self.aft_tube is not None and self.mid_transition is None:
            raise ValueError("aft_tube requires a mid_transition")
        # tail_transition requires at least forward_tube: forward_tube is a required field on
        # every VehicleGeometry, so this half of rule 3 is unconditionally satisfied already --
        # kept as documentation, not a reachable branch.
        return self

    @pydantic.model_validator(mode="after")
    def _check_fin_station(self) -> VehicleGeometry:
        total_length = self.total_length
        station = self.fins.station
        if station > total_length + _STATION_BOUNDARY_ATOL:
            raise ValueError(
                f"fins.station={station!r} does not lie on a body component "
                f"(0 <= station <= total_length={total_length!r})"
            )
        if station + self.fins.root_chord > total_length + _STATION_BOUNDARY_ATOL:
            raise ValueError(
                f"fins.station + fins.root_chord = {station + self.fins.root_chord!r} exceeds "
                f"total_length={total_length!r}"
            )
        return self

    # -- derived properties: the authority for reference_area/reference_diameter/total_length --

    @property
    def body_components(self) -> tuple[_BodyComponent, ...]:
        """Ordered (nose tip to aft) tuple of present body components -- fins and the launch lug
        are not body components."""
        components: list[_BodyComponent] = [self.nose, self.forward_tube]
        if self.mid_transition is not None:
            components.append(self.mid_transition)
        if self.aft_tube is not None:
            components.append(self.aft_tube)
        if self.tail_transition is not None:
            components.append(self.tail_transition)
        return tuple(components)

    @property
    def max_body_diameter(self) -> float:
        diameters = [self.nose.base_diameter, self.forward_tube.diameter]
        if self.mid_transition is not None:
            diameters += [self.mid_transition.fore_diameter, self.mid_transition.aft_diameter]
        if self.aft_tube is not None:
            diameters.append(self.aft_tube.diameter)
        if self.tail_transition is not None:
            diameters += [self.tail_transition.fore_diameter, self.tail_transition.aft_diameter]
        return max(diameters)

    @property
    def max_diameter_component(self) -> str:
        """Which field sets `max_body_diameter` -- used by `Rocket`'s cross-check validator
        (config/rocket.py) to make a mismatch error actionable."""
        candidates: list[tuple[str, float]] = [
            ("nose.base_diameter", self.nose.base_diameter),
            ("forward_tube.diameter", self.forward_tube.diameter),
        ]
        if self.mid_transition is not None:
            candidates.append(("mid_transition.fore_diameter", self.mid_transition.fore_diameter))
            candidates.append(("mid_transition.aft_diameter", self.mid_transition.aft_diameter))
        if self.aft_tube is not None:
            candidates.append(("aft_tube.diameter", self.aft_tube.diameter))
        if self.tail_transition is not None:
            candidates.append(("tail_transition.fore_diameter", self.tail_transition.fore_diameter))
            candidates.append(("tail_transition.aft_diameter", self.tail_transition.aft_diameter))
        return max(candidates, key=lambda pair: pair[1])[0]

    @property
    def reference_diameter(self) -> float:
        """The "caliber" definition."""
        return self.max_body_diameter

    @property
    def reference_area(self) -> float:
        return math.pi / 4 * self.reference_diameter**2

    @property
    def total_length(self) -> float:
        """Sum of all body-component lengths. Fins are excluded (a fin set does not extend the
        vehicle's own length -- `fins.station + fins.root_chord` is checked separately, against
        this same total)."""
        return sum(component.length for component in self.body_components)

    @property
    def fineness_ratio(self) -> float:
        return self.total_length / self.max_body_diameter

    @property
    def nose_fineness_ratio(self) -> float:
        return self.nose.length / self.nose.base_diameter

    @property
    def base_diameter(self) -> float:
        """The aft-most diameter of the last body component -- not generally equal to
        `max_body_diameter` (e.g. a boattail narrows the base below the vehicle's caliber)."""
        return _aft_diameter(self.body_components[-1])

    @property
    def wetted_area_body(self) -> float:
        """Sum over body components. Nose: right-circular-cone closed form (module docstring --
        exact for `shape="conical"`, a documented approximation otherwise; see
        `models/aerodynamics/openrocket/shapes.py` for the exact quadrature, not reachable from
        here by design). Tubes: `pi*d*L`. Transitions: frustum lateral surface."""
        total = _cone_lateral_area(self.nose.base_diameter / 2, self.nose.length)
        total += _tube_lateral_area(self.forward_tube.diameter, self.forward_tube.length)
        if self.mid_transition is not None:
            total += _frustum_lateral_area(
                self.mid_transition.fore_diameter,
                self.mid_transition.aft_diameter,
                self.mid_transition.length,
            )
        if self.aft_tube is not None:
            total += _tube_lateral_area(self.aft_tube.diameter, self.aft_tube.length)
        if self.tail_transition is not None:
            total += _frustum_lateral_area(
                self.tail_transition.fore_diameter,
                self.tail_transition.aft_diameter,
                self.tail_transition.length,
            )
        return total

    @property
    def wetted_area_fins(self) -> float:
        """Both sides of every fin."""
        fins = self.fins
        return 2 * fins.count * (fins.root_chord + fins.tip_chord) / 2 * fins.semispan

    @property
    def fin_frontal_area(self) -> float:
        fins = self.fins
        return fins.count * fins.thickness * fins.semispan

    @property
    def mean_aerodynamic_chord(self) -> float:
        return (self.fins.root_chord + self.fins.tip_chord) / 2

    @property
    def fin_root_radius(self) -> float:
        return self.body_radius_at(self.fins.station)

    @property
    def fin_area(self) -> float:
        """One fin, one side."""
        fins = self.fins
        return (fins.root_chord + fins.tip_chord) / 2 * fins.semispan

    @property
    def leading_edge_sweep_angle(self) -> float:
        return math.atan(self.fins.sweep_length / self.fins.semispan)

    @property
    def midchord_sweep_angle(self) -> float:
        fins = self.fins
        midchord_offset = fins.sweep_length + (fins.tip_chord - fins.root_chord) / 2
        return math.atan(midchord_offset / fins.semispan)

    def body_radius_at(self, x: float) -> float:
        """Body radius at axial station `x` (metres aft of the nose tip), piecewise over the
        component stack. Linear interpolation inside a transition; the nose uses a simple
        conical linear taper regardless of its declared `shape` -- a documented approximation
        for non-conical shapes, kept here by design (see module docstring and
        `models/aerodynamics/openrocket/shapes.py` for the exact radius profile)."""
        position = 0.0
        for component in self.body_components:
            end = position + component.length
            if position - _STATION_BOUNDARY_ATOL <= x <= end + _STATION_BOUNDARY_ATOL:
                if isinstance(component, NoseCone):
                    base_radius = component.base_diameter / 2
                    if component.length == 0:
                        return base_radius
                    fraction = (x - position) / component.length
                    return fraction * base_radius
                if isinstance(component, BodyTube):
                    return component.diameter / 2
                fore_radius = component.fore_diameter / 2
                aft_radius = component.aft_diameter / 2
                if component.length == 0:
                    return aft_radius
                fraction = (x - position) / component.length
                return fore_radius + fraction * (aft_radius - fore_radius)
            position = end
        raise ValueError(f"x={x!r} does not lie on any body component (0 <= x <= {position!r})")
