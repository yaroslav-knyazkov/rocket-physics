"""Seam 3 (§4.2): one `typing.Protocol` per physics model family, array-in/array-out, carrying
the leading ensemble axis (D3). Adapters are PURE (L1, §4.1): no I/O, no module-level state.

Two method signatures are given directly by the architecture (§4.2) and anchor the convention
every family below follows: `AtmosphereModel.state(altitude) -> AtmosphereState` and
`ThrustModel.thrust(t, ambient_pressure) -> float | array`.

The other five families' exact method signatures (gravity, mass, wind, actuation, sensors) are
not given an example in the architecture text — this module's choices for them are a judgment
call, grounded in what M1's RHS (§5.4.1) actually needs where possible (gravity's scalar
magnitude, mass's flow rate) and by analogy elsewhere (wind/actuation/sensors, none of which M1
uses). They are an internal seam, not the public API (`api.py`, Seam 1, still unbuilt), so
revising a shape here is cheap — flagged in the RP-006 report for the architect to confirm."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

import numpy as np


@dataclass(frozen=True)
class AtmosphereState:
    """`density` is the minimal shape every adapter must be able to fill (§4.2's own example).
    `ambient_pressure`/`ambient_temperature`/`speed_of_sound` (RP-008+: the ISA tier,
    `models/atmosphere/isa.py`) are optional and default `None` so a density-only adapter
    (`ConstantAtmosphere`) needs no change — named `ambient_pressure` to match
    `ThrustModel.thrust()`'s existing parameter of the same physical quantity, one spelling
    project-wide."""

    density: np.ndarray
    ambient_pressure: np.ndarray | None = None
    ambient_temperature: np.ndarray | None = None
    speed_of_sound: np.ndarray | None = None


@runtime_checkable
class AtmosphereModel(Protocol):
    def state(self, altitude: np.ndarray) -> AtmosphereState: ...


@runtime_checkable
class GravityMagnitudeModel(Protocol):
    """Renamed from the earlier `GravityModel` (§17): M1's RHS uses gravity as a scalar
    magnitude (`g` in `dV/dt = (T-D)/m - g*sin(theta)`, §5.4.1), not a vector —
    `magnitude(altitude)` is this seam's judgment-call signature, unchanged by the rename."""

    def magnitude(self, altitude: np.ndarray) -> np.ndarray: ...


@runtime_checkable
class GravityDirectionModel(Protocol):
    """New (§17): the other half of gravity, split out so magnitude and direction adapters can
    be selected and composed independently (`models/gravity/composite.py::CompositeGravity`)
    instead of one adapter per (magnitude, direction) combination. `position`'s shape/frame is
    deliberately left unspecified here — no adapter beyond flat-Earth exists yet, and
    flat-Earth's own implementation ignores the argument entirely (direction is
    position-independent by definition, gravity.tex line 65-69). The first adapter that
    actually needs a concrete position representation (radial: distance from Earth's centre;
    ellipsoidal: geodetic lat/lon) is the one that gets to fix this shape — deferred by
    construction, not by oversight, same spirit as this module's other judgment calls."""

    def direction(self, position: np.ndarray) -> np.ndarray: ...


@dataclass(frozen=True)
class FlowState:
    """The inputs an `AeroModel` needs to compute coefficients: Mach number and angle of
    attack, both array-shaped over the ensemble axis. M1 (§5.4.1) is zero-lift/zero-AoA by
    construction and does not use this family at all; no adapter exists for it yet."""

    mach: np.ndarray
    angle_of_attack: np.ndarray


@dataclass(frozen=True)
class ControlState:
    """Actuator positions (e.g. airbrake extension) an `AeroModel` may need. Empty/unused
    until an actuation-dependent aero adapter exists."""

    values: dict[str, np.ndarray]


@dataclass(frozen=True)
class AeroCoefficients:
    drag: np.ndarray
    lift: np.ndarray


@runtime_checkable
class AeroModel(Protocol):
    def coefficients(self, flow: FlowState, controls: ControlState) -> AeroCoefficients: ...


@runtime_checkable
class LiftingAero(Protocol):
    """Normal-force data for the rotating-body models (`models/aerodynamics/lifting.py`):
    `normal_slope(mach)` is `(C_N_alpha per rad, x_cp in m aft of the nose)` in the limit
    `alpha -> 0`, both shaped like `mach` (the pitch frequency and the step-size limits use it).
    `normal_force(mach, alpha_t)` is `(C_N >= 0, x_cp)` at the total angle of attack `alpha_t` in
    `[0, pi]`, both shaped like `mach`. Raises `ModelError` for a Mach number the data does not
    cover."""

    def normal_slope(self, mach: np.ndarray) -> tuple[np.ndarray, np.ndarray]: ...

    def normal_force(
        self, mach: np.ndarray, alpha_t: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]: ...


@runtime_checkable
class ThrustModel(Protocol):
    def thrust(self, t: np.ndarray, ambient_pressure: np.ndarray) -> np.ndarray: ...


@runtime_checkable
class MassModel(Protocol):
    """M1's RHS needs the mass *flow rate* (`dm/dt = -mdot(t)`, §5.4.1) — mass itself is a
    state-vector component (`types/state.py`), not something queried from a model.

    `thrust` (RP-thrust-depletion): the thrust-curve-coupled depletion method
    (`thrust.tex` §model:thrust:depletion, "Thrust-curve coupled") needs `T(t)` to compute
    `mdot(t) = T(t) / (g0*Isp)` — `flow_rate` cannot stay a pure function of `t` alone for that
    adapter. Defaulted to `None` rather than made unconditionally mandatory: every existing
    call site (`dynamics/translational.py`'s `mass_flow_rate(t)` closure, and every adapter that
    does not need it, e.g. `LinearBurnMass`) keeps calling/implementing this with one argument,
    unchanged. An adapter that does need `thrust` (e.g. `FromCurveMass`) raises `ModelError` if
    it is called without one, rather than silently returning nonsense."""

    def flow_rate(self, t: np.ndarray, thrust: np.ndarray | None = None) -> np.ndarray: ...


@runtime_checkable
class WindModel(Protocol):
    """`velocity(height, t)` is the velocity of the air over the ground, `(..., 3)` in North, East,
    Down, at `height` above the ground (the launch pad, not sea level). The result has the shape of
    `height` plus a last axis of 3. It reaches the forces only through `Surroundings`."""

    def velocity(self, height: np.ndarray, t: np.ndarray) -> np.ndarray: ...


@runtime_checkable
class ActuationModel(Protocol):
    """Where an actuator is `elapsed` seconds after it started at `start` and was given `command`
    (held since then), e.g. the air brake extension (`models/actuation/rate_limited.py`)."""

    def position(
        self, start: np.ndarray | float, command: np.ndarray | float, elapsed: np.ndarray | float
    ) -> np.ndarray: ...


@runtime_checkable
class SensorModel(Protocol):
    """Unused by M1. `measure` maps a true physical quantity to what a sensor reports (ideal:
    identity; noisy: `+ Generator`-sourced noise, I3)."""

    def measure(self, true_value: np.ndarray) -> np.ndarray: ...
