"""`dynamics/loads.py` -- L2: the force and the moment on a rigid body (architecture-dof-ekf §3.3,
§4.2, §4.3, §4.6), shared by the planar and the 6DOF model.

`total_loads` returns the force on the centre of mass (NED) and the moment about it (body axes),
with every term kept in a breakdown for logs and tests:

    F = T + F_A + F_N + m g + F_chute + sum(F_actuator) + sum(F_extra)
    M = M_T + M_N + M_damp + M_roll + M_jet + sum(M_actuator)

The point mass is the limit of this rigid body: with the rocket axis along the relative wind the
angle of attack is zero, the normal force and every moment vanish, and `F` equals
`translational.total_force` exactly (same drag formula, same order of the sum).

The axial coefficient `C_A(Ma, alpha)` comes from an `AxialAero` and is a **body-axis** quantity:
the force along the wind is `C_D = C_A cos(alpha) + C_N sin(alpha)`, so most of the rise of drag
with the angle of attack comes from the normal force (`architecture-alpha-drag.md` section 2).
Three adapters exist: the default `OpenRocketAxial` (`C_A = f(alpha) C_D0(Ma)`, OpenRocket's signed
multiplier, which also turns the force around for a tail-first flight), a user table `c_a(Ma,
alpha)` (`TableAxialAero`), and `BodyDragAxial` (`C_A = C_D0(Ma)`, no angle dependence: an analytic
oracle for tests, not the physical default).

The normal force is `C_N(Ma, alpha)` at its centre of pressure `x_cp(Ma, alpha)` from
`LiftingAero.normal_force`.

Implements: eq:aero:flow-angles
Implements: eq:aero:axial
Implements: eq:aero:normal-force
Implements: eq:aero:normal-moment
Implements: eq:aero:damping
Implements: eq:aero:roll
Implements: eq:thrust:misalignment
Implements: eq:flight:jet-damping
Implements: eq:flight:rigid-loads
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from typing import Protocol

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from rocket_physics.actuators.interface import Loads
from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.dynamics.axis import cross, norm
from rocket_physics.dynamics.forces import drag_force, weight
from rocket_physics.dynamics.parachute import chute_drag_vector
from rocket_physics.dynamics.surroundings import Conditions
from rocket_physics.dynamics.translational import Air, ForceSources, ModelOutput, canopy_density
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.models.aerodynamics.openrocket.axial import (
    axial_multiplier,
    axial_multiplier_float,
)
from rocket_physics.models.mass.properties import MassProperties
from rocket_physics.models.protocols import LiftingAero
from rocket_physics.types.frames import REST_SPEED_EPS
from rocket_physics.types.state import sixdof_state

_COLUMNS = sixdof_state().slices
_N_BODY_COLUMNS = sixdof_state().n_state  # actuator states follow `omega`


# -- body axes and flow angles ------------------------------------------------------------------


@dataclass(frozen=True)
class BodyAxes:
    """`R` is `(N, 3, 3)`, body components -> NED: `v_ned = R v_b`; `x_b = R[:, :, 0]` is the
    rocket axis towards the nose, `y_b` to the right, `z_b` down for a level rocket."""

    R: np.ndarray

    @classmethod
    def from_quaternion(cls, quat: np.ndarray) -> BodyAxes:
        return cls(rotation_matrix(quat))

    @property
    def x_b(self) -> np.ndarray:
        return self.R[:, :, 0]

    def to_ned(self, v_body: np.ndarray) -> np.ndarray:
        return np.einsum("nij,nj->ni", self.R, v_body)

    def to_body(self, v_ned: np.ndarray) -> np.ndarray:
        return np.einsum("nji,nj->ni", self.R, v_ned)


@dataclass(frozen=True)
class FlowAngles:
    """The air as the rocket sees it, from `v_rel` in body axes `(u, v, w)`; each `(N,)`, radians.
    All zero below `REST_SPEED_EPS` (no air to see)."""

    alpha: np.ndarray  # atan2(w, u)
    beta: np.ndarray  # asin(v / |v_rel|)
    alpha_t: np.ndarray  # total angle of attack, atan2(sqrt(v^2 + w^2), u) >= 0
    phi: np.ndarray  # windward meridian, atan2(v, w)


def flow_angles(v_rel_body: np.ndarray) -> FlowAngles:
    """Angles of attack and sideslip from the relative velocity in body axes `(N, 3)`.

    Implements: eq:aero:flow-angles
    """
    u, v, w = v_rel_body[:, 0], v_rel_body[:, 1], v_rel_body[:, 2]
    speed = norm(v_rel_body)
    moving = speed >= REST_SPEED_EPS
    safe_speed = np.where(moving, speed, 1.0)
    crossflow = np.hypot(v, w)
    zero = np.zeros_like(speed)
    return FlowAngles(
        alpha=np.where(moving, np.arctan2(w, u), zero),
        beta=np.where(moving, np.arcsin(np.clip(v / safe_speed, -1.0, 1.0)), zero),
        alpha_t=np.where(moving, np.arctan2(crossflow, u), zero),
        phi=np.where(moving, np.arctan2(v, w), zero),
    )


# -- the axial coefficient seam -----------------------------------------------------------------


class AxialAero(Protocol):
    """`C_A(Ma, alpha_t)`: the **body-axis** axial force coefficient, both arguments `(N,)`. Not the
    wind-axis drag: the normal force carries the rest (`C_D = C_A cos(alpha) + C_N sin(alpha)`)."""

    def __call__(self, mach: np.ndarray, alpha_t: np.ndarray) -> np.ndarray: ...


class OpenRocketAxial:
    """The default axial coefficient: OpenRocket's `C_A = f(alpha_t) C_D0(Ma)` with the signed
    multiplier of `models/aerodynamics/openrocket/axial.py` (1 at zero angle, 1.3 at 17 degrees,
    0 at 90 degrees, negative beyond: a tail-first flight is still braked)."""

    def __init__(self, drag_coefficient: Callable[[np.ndarray], np.ndarray]) -> None:
        self._drag_coefficient = drag_coefficient

    def __call__(self, mach: np.ndarray, alpha_t: np.ndarray) -> np.ndarray:
        return axial_multiplier(alpha_t) * np.asarray(self._drag_coefficient(mach), dtype=float)

    def at_float(self, mach: np.ndarray, alpha_t: float) -> float:
        """`C_A` of one sample (`mach` of shape `(1,)`) at a Python-float angle: the scalar form
        the fast planar step uses; equal to `__call__`."""
        c_d0 = np.asarray(self._drag_coefficient(mach), dtype=float).item()
        return axial_multiplier_float(alpha_t) * c_d0


class BodyDragAxial:
    """`C_A = C_D0(Ma)`, the drag of the point mass, the same at every angle of attack: the analytic
    adapter (the rigid body at zero angle is the point mass), kept for tests. It is not the
    physical default (`OpenRocketAxial` is), and for a tail-first flight it pushes along the
    motion."""

    def __init__(self, drag_coefficient: Callable[[np.ndarray], np.ndarray]) -> None:
        self._drag_coefficient = drag_coefficient

    def __call__(self, mach: np.ndarray, alpha_t: np.ndarray) -> np.ndarray:
        del alpha_t  # no angle dependence by definition
        return np.asarray(self._drag_coefficient(mach), dtype=float)


class TableAxialAero:
    """A user table of the **body-axis** `C_A(Ma, alpha)` (CFD or other data), bilinear between the
    grid points. It overrides the default. A wind-axis `C_D(alpha)` must be converted first,
    `C_A = C_D cos(alpha) - C_L sin(alpha)`. Asking outside the grid is a `ModelError`, no clamping:
    a flight that turns over at apogee needs alpha up to 180 degrees.

    `c_a[i][j]` belongs to `mach[i]` and `alpha[j]` (radians, `alpha_t >= 0`)."""

    def __init__(self, mach: list[float], alpha: list[float], c_a: list[list[float]]) -> None:
        mach_a, alpha_a, table = np.array(mach), np.array(alpha), np.array(c_a)
        if mach_a.size < 2 or alpha_a.size < 2:
            raise ConfigError("the axial table needs at least two Mach and two alpha values")
        if table.shape != (mach_a.size, alpha_a.size):
            raise ConfigError(
                f"the axial table c_a has shape {table.shape}, expected "
                f"({mach_a.size}, {alpha_a.size}): one row per Mach, one column per alpha"
            )
        if np.any(np.diff(mach_a) <= 0.0) or np.any(np.diff(alpha_a) <= 0.0):
            raise ConfigError("the axial table's mach and alpha must be strictly increasing")
        self._mach, self._alpha = mach_a, alpha_a
        self._interpolator = RegularGridInterpolator((mach_a, alpha_a), table)

    def __call__(self, mach: np.ndarray, alpha_t: np.ndarray) -> np.ndarray:
        for name, grid, values, unit in (
            ("Mach", self._mach, mach, 1.0),
            ("alpha", self._alpha, alpha_t, 180.0 / math.pi),
        ):
            if np.any((values < grid[0]) | (values > grid[-1])):
                suffix = " deg" if name == "alpha" else ""
                raise ModelError(
                    f"the axial table covers {name} {grid[0] * unit:.6g}..{grid[-1] * unit:.6g}"
                    f"{suffix}; asked for {values.min() * unit:.6g}..{values.max() * unit:.6g}"
                    f"{suffix}. Extend the table (a flight that turns over at apogee needs alpha "
                    "up to 180 deg)."
                )
        return self._interpolator(np.stack([mach, alpha_t], axis=-1))


# -- what a rigid body needs besides a point mass -----------------------------------------------


@dataclass(frozen=True)
class ThrustGeometry:
    """Where the thrust acts. `nozzle_station` is metres aft of the nose tip; `offset_y/z` the
    radial offset of the thrust line; `misalignment` the angle between the thrust line and the
    rocket axis, `azimuth` its direction in the body y-z plane (radians)."""

    nozzle_station: float
    offset_y: float = 0.0
    offset_z: float = 0.0
    misalignment: float = 0.0
    azimuth: float = 0.0

    def direction(self) -> np.ndarray:
        """`x_t^b = (cos e, sin e cos eta, sin e sin eta)`.

        Implements: eq:thrust:misalignment
        """
        e, eta = self.misalignment, self.azimuth
        return np.array([math.cos(e), math.sin(e) * math.cos(eta), math.sin(e) * math.sin(eta)])


@dataclass(frozen=True)
class BodyContext:
    """Everything an actuator may look at in a rigid-body evaluation (see `actuators/rigid_body`).
    `actuator_state` is every actuator column of `y` after `omega`, `(N, m)`."""

    t: float
    step: int
    pos: np.ndarray
    vel: np.ndarray
    mass: np.ndarray
    quat: np.ndarray
    omega: np.ndarray
    actuator_state: np.ndarray
    air: Air
    mach: np.ndarray
    flow: FlowAngles


#: An actuator seen by the rigid body: its force (NED) and moment (body axes) in this context.
ActuatorLoads = Callable[[BodyContext], Loads]

#: The derivative `(N, m)` of the `m` state columns an actuator owns (wheel momentum).
ActuatorStateRate = Callable[[BodyContext], np.ndarray]


@dataclass(frozen=True)
class RigidBodyModels:
    """What only a rigid body needs. Damping and roll coefficients are inputs of the scenario
    (`c_mq < 0` and `c_lp < 0` damp). `mass_flow_rate(t)` is the burn rate, `>= 0`.

    `actuator_state_rates` are joined side by side, in this order, into the derivative of the
    columns after `omega`; they must follow the order of the columns the actuators read."""

    mass: MassProperties
    lifting: LiftingAero
    axial: AxialAero
    reference_area: float
    reference_diameter: float
    c_lp: float
    c_mq: float
    thrust_geometry: ThrustGeometry
    mass_flow_rate: Callable[[float], ModelOutput]
    c_l0: float = 0.0  # roll forcing (fin cant); zero unless given
    jet_damping: bool = True
    actuators: Mapping[str, ActuatorLoads] = field(default_factory=dict)
    actuator_state_rates: tuple[ActuatorStateRate, ...] = ()


@dataclass(frozen=True)
class LoadsBreakdown:
    """The total and each term, kept for logs and tests. `force_ned` includes the weight."""

    force_ned: np.ndarray  # (N, 3)
    moment_body: np.ndarray  # (N, 3), about the centre of mass
    terms: dict[str, Loads]
    inertia: np.ndarray  # (N, 3, 3), the inertia the moment acts on
    x_cg: np.ndarray  # (N,), metres aft of the nose tip
    flow: FlowAngles  # the angles the aerodynamic terms were computed at
    mach: np.ndarray  # (N,)
    dynamic_pressure: np.ndarray  # (N,), Pa
    actuator_state_rate: np.ndarray | None = None  # (N, m): d/dt of the columns after `omega`


# -- the loads ----------------------------------------------------------------------------------


def air_around(
    sources: ForceSources, t: float | np.ndarray, pos: np.ndarray, vel: np.ndarray
) -> tuple[Conditions, Air, np.ndarray]:
    """The surroundings at `pos`, the air the body moves through (`Air`, with its state) and the
    Mach number (0 where the atmosphere gives no speed of sound, as in the point mass). A rigid
    body needs an atmosphere: its aerodynamic loads depend on it."""
    where = sources.surroundings.at(t, pos)
    v_rel = vel - where.v_air
    speed = norm(v_rel)
    if sources.atmosphere is None:
        raise ModelError("a rigid-body flight needs an atmosphere: the aerodynamic loads need it")
    state = sources.atmosphere.state(where.altitude)
    air = Air(where.altitude, v_rel, speed, state)
    if state.speed_of_sound is None:
        mach = np.zeros_like(speed)  # a flat drag; the scenario checks this is allowed
    else:
        mach = speed / state.speed_of_sound
    return where, air, mach


def total_loads(
    sources: ForceSources,
    rigid: RigidBodyModels,
    t: float,
    step: int,
    y: np.ndarray,
    axes: BodyAxes,
    chute_cd_area: np.ndarray | None = None,
) -> LoadsBreakdown:
    """The force and moment at state `y` `(N, 14 + m)` (`pos, vel, mass, quat, omega`, then the
    actuator states). Needs an atmosphere in `sources` (the aerodynamic loads depend on it)."""
    pos, vel = y[:, _COLUMNS["pos"]], y[:, _COLUMNS["vel"]]
    mass = y[:, _COLUMNS["mass"]][:, 0]
    quat, omega = y[:, _COLUMNS["quat"]], y[:, _COLUMNS["omega"]]

    where, air, mach = air_around(sources, t, pos, vel)
    v_rel, speed, state = air.v_rel, air.speed, air.state
    assert state is not None  # air_around refused a missing atmosphere
    v_body = axes.to_body(v_rel)
    flow = flow_angles(v_body)
    x_cg, inertia = rigid.mass.at(mass)

    terms: dict[str, Loads] = {}
    terms["thrust"] = _thrust(sources, rigid, t, air, x_cg, axes)
    terms["axial"] = _axial(rigid, state.density, speed, mach, flow, axes)
    terms["normal"] = _normal(rigid, state.density, speed, mach, flow, x_cg, axes, v_body)
    terms["damping"] = _damping(rigid, state.density, speed, omega)
    terms["roll"] = _roll(rigid, state.density, speed)
    terms["jet"] = _jet_damping(rigid, t, x_cg, omega)
    terms["weight"] = Loads(force=weight(mass, where.g), moment=np.zeros_like(pos))
    if chute_cd_area is not None and chute_cd_area.any():  # nothing to add while all are closed
        chute = chute_drag_vector(canopy_density(state), v_rel, chute_cd_area)
        terms["chute"] = Loads(force=chute, moment=np.zeros_like(pos))
    context = BodyContext(
        t, step, pos, vel, mass, quat, omega, y[:, _N_BODY_COLUMNS:], air, mach, flow
    )
    for name, actuator in rigid.actuators.items():
        terms[name] = actuator(context)
    state_rates = [rate(context) for rate in rigid.actuator_state_rates]
    actuator_state_rate = np.concatenate(state_rates, axis=-1) if state_rates else None
    if sources.extra_forces:  # force only, at the centre of mass
        extra = sum(extra(t, step, pos, vel, mass, air) for extra in sources.extra_forces)
        terms["extra"] = Loads(force=extra, moment=np.zeros_like(pos))

    force = sum(term.force for term in terms.values())
    moment = sum(term.moment for term in terms.values())
    dynamic_pressure = 0.5 * state.density * speed**2
    return LoadsBreakdown(
        force, moment, terms, inertia, x_cg, flow, mach, dynamic_pressure, actuator_state_rate
    )


def _no_moment(force: np.ndarray) -> Loads:
    return Loads(force=force, moment=np.zeros_like(force))


def _thrust(
    sources: ForceSources,
    rigid: RigidBodyModels,
    t: float,
    air: Air,
    x_cg: np.ndarray,
    axes: BodyAxes,
) -> Loads:
    """`F_T = T x_t^b`, `M_T = r_n x F_T`, `r_n = (x_cg - x_n, y_n, z_n)`."""
    if sources.thrust_at_altitude is None:
        magnitude = sources.thrust(t)
    else:
        magnitude = sources.thrust_at_altitude(t, air.altitude)
    n = air.speed.shape[0]
    thrust = np.broadcast_to(np.asarray(magnitude, dtype=float), (n,))
    geometry = rigid.thrust_geometry
    force_body = thrust[:, np.newaxis] * geometry.direction()
    arm = np.empty((n, 3))
    arm[:, 0] = x_cg - geometry.nozzle_station
    arm[:, 1] = geometry.offset_y
    arm[:, 2] = geometry.offset_z
    return Loads(force=axes.to_ned(force_body), moment=cross(arm, force_body))


def _axial(
    rigid: RigidBodyModels,
    density: np.ndarray,
    speed: np.ndarray,
    mach: np.ndarray,
    flow: FlowAngles,
    axes: BodyAxes,
) -> Loads:
    """`F_A = -q S C_A(Ma, alpha_t) e_x`, written with the same `drag_force` as the point mass."""
    magnitude = drag_force(
        density=density,
        speed=speed,
        reference_area=rigid.reference_area,
        drag_coefficient=rigid.axial(mach, flow.alpha_t),
    )
    force_body = np.zeros(speed.shape + (3,))
    force_body[:, 0] = -magnitude
    return _no_moment(axes.to_ned(force_body))


def _normal(
    rigid: RigidBodyModels,
    density: np.ndarray,
    speed: np.ndarray,
    mach: np.ndarray,
    flow: FlowAngles,
    x_cg: np.ndarray,
    axes: BodyAxes,
    v_body: np.ndarray,
) -> Loads:
    """`F_N = -q S C_N(Ma, alpha_t) e_perp`; `M_N = r_cp x F_N`, `r_cp = (x_cg - x_cp(Ma, alpha_t))
    e_x`. `v_body` is the relative velocity in body axes (already known to the caller).

    Implements: eq:aero:normal-force
    Implements: eq:aero:normal-moment
    """
    c_n, x_cp = rigid.lifting.normal_force(mach, flow.alpha_t)
    dynamic_pressure = 0.5 * density * speed**2
    crossflow = np.hypot(v_body[:, 1], v_body[:, 2])
    has_crossflow = crossflow > 0.0
    safe_crossflow = np.where(has_crossflow, crossflow, 1.0)
    e_perp = np.zeros_like(v_body)  # zero when v = w = 0
    e_perp[:, 1] = np.where(has_crossflow, v_body[:, 1] / safe_crossflow, 0.0)
    e_perp[:, 2] = np.where(has_crossflow, v_body[:, 2] / safe_crossflow, 0.0)
    force_body = -(dynamic_pressure * rigid.reference_area * c_n)[:, np.newaxis] * e_perp
    arm = np.zeros_like(v_body)
    arm[:, 0] = x_cg - x_cp
    return Loads(force=axes.to_ned(force_body), moment=cross(arm, force_body))


def _damping(
    rigid: RigidBodyModels, density: np.ndarray, speed: np.ndarray, omega: np.ndarray
) -> Loads:
    """`M = q S d (d / 2|v|) (C_lp p, C_mq q, C_mq r)`; `C_nr = C_mq` by symmetry. Zero at rest.

    Implements: eq:aero:damping
    """
    moving = speed >= REST_SPEED_EPS
    dynamic_pressure = 0.5 * density * speed**2
    arm = rigid.reference_diameter / (2.0 * np.where(moving, speed, 1.0))
    scale = np.where(
        moving, dynamic_pressure * rigid.reference_area * rigid.reference_diameter * arm, 0.0
    )
    coefficients = np.array([rigid.c_lp, rigid.c_mq, rigid.c_mq])
    moment = scale[:, np.newaxis] * coefficients * omega
    return Loads(force=np.zeros_like(moment), moment=moment)


def _roll(rigid: RigidBodyModels, density: np.ndarray, speed: np.ndarray) -> Loads:
    """`M = q S d C_l0 e_x`.

    Implements: eq:aero:roll
    """
    moment = np.zeros(speed.shape + (3,))
    moment[:, 0] = (
        0.5 * density * speed**2 * rigid.reference_area * rigid.reference_diameter * rigid.c_l0
    )
    return Loads(force=np.zeros_like(moment), moment=moment)


def _jet_damping(rigid: RigidBodyModels, t: float, x_cg: np.ndarray, omega: np.ndarray) -> Loads:
    """`M = -mdot_f (x_n - x_cg)^2 (0, q, r)`, the roll part neglected.

    Implements: eq:flight:jet-damping
    """
    moment = np.zeros_like(omega)
    if rigid.jet_damping:
        arm = rigid.thrust_geometry.nozzle_station - x_cg
        rate = np.broadcast_to(np.asarray(rigid.mass_flow_rate(t), dtype=float), x_cg.shape)
        moment[:, 1:] = -(rate * arm**2)[:, np.newaxis] * omega[:, 1:]
    return Loads(force=np.zeros_like(moment), moment=moment)
