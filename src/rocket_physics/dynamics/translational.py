"""`dynamics/translational.py` -- L2: the point mass, `m dv/dt = sum(F)` in 3D
(architecture-eci-frames §6.2).

Implements: eq:flight:newton
Implements: eq:flight:m1-vector

In the point mass only gravity acts off the rocket axis: thrust, drag, canopy and every actuator
force are along it (an extra force across the axis is refused).

Every model shares `total_force`; a model differs only in where its rocket axis points. The
state is `(pos, vel, mass)`, shape `(N, 7)`. Thrust contains the momentum of the exhaust, so the
equation is `m dv/dt`, not `d(mv)/dt`.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from rocket_physics.dynamics.axis import direction, norm, point_mass_axis
from rocket_physics.dynamics.forces import drag_vector, thrust_force, weight
from rocket_physics.dynamics.parachute import chute_drag_vector
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.errors import ModelError
from rocket_physics.models.protocols import AtmosphereModel, AtmosphereState

#: An extra force counts as axial while its part across the axis is below this share of it.
AXIAL_RTOL = 1e-8

#: A model output is a scalar or one value per ensemble member.
ModelOutput = np.ndarray | float

#: `drag(t, altitude, speed)`: drag magnitude at the altitude, for the speed through the air.
DragFn = Callable[[float, np.ndarray, np.ndarray], ModelOutput]


@dataclass(frozen=True)
class Air:
    """The air around the rocket at one force evaluation, worked out once and shared by every
    force. `v_rel` is the velocity through the air `(N, 3)`, `speed` its size. `state` is None
    when the flight was given no atmosphere."""

    altitude: np.ndarray
    v_rel: np.ndarray
    speed: np.ndarray
    state: AtmosphereState | None


#: `extra(t, step, pos, vel, mass, air) -> (N, 3)`: any further force, in the integration axes.
#: `step` is the index of the time step, so a random force can be drawn once per step and held
#: across the RK4 stages (a function of `t` alone cannot tell the stages of two steps apart).
ExtraForce = Callable[[float, int, np.ndarray, np.ndarray, np.ndarray, Air], np.ndarray]

#: `rhs(t, y, step) -> dy`, the `RHS` shape plus the step index.
type StepRHS = Callable[[float, np.ndarray, int], np.ndarray]


@dataclass(frozen=True)
class ForceSources:
    surroundings: Surroundings
    thrust: Callable[[float], ModelOutput]
    drag: DragFn
    extra_forces: tuple[ExtraForce, ...] = ()
    #: The air, asked once per force evaluation. Needed when a canopy is open, and by an actuator.
    atmosphere: AtmosphereModel | None = None
    #: `thrust_at_altitude(t, altitude)`: if given, used instead of `thrust(t)` (a thrust that
    #: follows the ambient pressure).
    thrust_at_altitude: Callable[[float, np.ndarray], ModelOutput] | None = None
    #: `drag_in_air(state, speed)`: if given (it needs `atmosphere`), used instead of `drag`, so
    #: the body does not ask the atmosphere a second time.
    drag_in_air: Callable[[AtmosphereState, np.ndarray], ModelOutput] | None = None


def total_force(
    sources: ForceSources,
    t: float,
    step: int,
    pos: np.ndarray,
    vel: np.ndarray,
    mass: np.ndarray,
    axis_from: Callable[[np.ndarray], np.ndarray],
    chute_cd_area: np.ndarray | None = None,
    axial_only: bool = True,
) -> np.ndarray:
    """`F = T + D + D_chute + m g + sum(extra)`. `axis_from(v_hat)` is the model's rocket axis,
    from the unit relative velocity. `chute_cd_area` is `C_D S` of the open canopies, `(N,)`.
    Only gravity may leave the axis: with `axial_only` an extra force across it is an error (on
    the rail the reaction takes the sideways part, so the rail turns this off)."""
    where = sources.surroundings.at(t, pos)
    v_rel = vel - where.v_air
    speed = norm(v_rel)
    v_hat = direction(v_rel, speed)
    state = None if sources.atmosphere is None else sources.atmosphere.state(where.altitude)
    air = Air(where.altitude, v_rel, speed, state)
    if sources.thrust_at_altitude is None:
        thrust_magnitude = sources.thrust(t)
    else:
        thrust_magnitude = sources.thrust_at_altitude(t, air.altitude)
    thrust = thrust_force(np.asarray(thrust_magnitude), axis_from(v_hat))
    if sources.drag_in_air is None:
        drag_magnitude = np.asarray(sources.drag(t, air.altitude, speed))
    else:
        assert state is not None, "drag_in_air needs an atmosphere"
        drag_magnitude = np.asarray(sources.drag_in_air(state, speed))
    force = thrust + drag_vector(drag_magnitude, v_hat) + weight(mass, where.g)
    if chute_cd_area is not None and chute_cd_area.any():  # nothing to add while all are closed
        force = force + chute_drag_vector(canopy_density(state), v_rel, chute_cd_area)
    axis = axis_from(v_hat)
    for extra in sources.extra_forces:
        extra_force = extra(t, step, pos, vel, mass, air)
        if axial_only:
            require_axial(extra_force, axis)
        force = force + extra_force
    return force


def require_axial(extra_force: np.ndarray, axis: np.ndarray) -> None:
    """The point mass cannot turn, so a force across its axis would be unphysical: refuse it."""
    across = extra_force - np.sum(extra_force * axis, axis=-1, keepdims=True) * axis
    if np.any(norm(across) > AXIAL_RTOL * norm(extra_force)):
        raise ModelError(
            "the point mass only takes forces along its axis (gravity aside); an extra force "
            "with a sideways part needs the rotation run"
        )


def canopy_density(state: AtmosphereState | None) -> np.ndarray:
    """The density of the air, which the canopy drag needs."""
    if state is None:
        raise ModelError("a parachute is open but no atmosphere was given")
    return np.asarray(state.density)


def make_point_rhs(
    sources: ForceSources,
    mass_flow_rate: Callable[[float], ModelOutput],
    rail_direction: np.ndarray,
    chute_cd_area: np.ndarray | None = None,
) -> StepRHS:
    """The free-flight RHS of the point mass, axis `x_r` along the unit relative velocity.
    `rail_direction` is `(N, 3)` and only used where `v_rel` vanishes. `chute_cd_area` is the
    `C_D S` of the canopies open for each member, `(N,)`: it does not change within the RHS."""

    def rhs(t: float, y: np.ndarray, step: int) -> np.ndarray:
        pos, vel, mass = y[:, 0:3], y[:, 3:6], y[:, 6]
        force = total_force(
            sources,
            t,
            step,
            pos,
            vel,
            mass,
            lambda v_hat: point_mass_axis(v_hat, rail_direction),
            chute_cd_area,
        )
        dy = np.empty_like(y)
        dy[:, 0:3] = vel
        dy[:, 3:6] = force / mass[:, np.newaxis]
        dy[:, 6] = -np.asarray(mass_flow_rate(t))
        return dy

    return rhs
