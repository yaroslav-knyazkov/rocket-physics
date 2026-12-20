"""`dynamics/translational.py` -- L2: the point mass, `m dv/dt = sum(F)` in 3D
(architecture-eci-frames §6.2).

Implements: eq:flight:newton
Implements: eq:flight:m1-vector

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

#: A model output is a scalar or one value per ensemble member.
ModelOutput = np.ndarray | float

#: `drag(t, altitude, speed)`: drag magnitude at the altitude, for the speed through the air.
DragFn = Callable[[float, np.ndarray, np.ndarray], ModelOutput]

#: `extra(t, step, pos, vel) -> (N, 3)`: any further force, in the integration axes. `step` is
#: the index of the time step, so a random force can be drawn once per step and held across the
#: RK4 stages (a function of `t` alone cannot tell the stages of two steps apart).
ExtraForce = Callable[[float, int, np.ndarray, np.ndarray], np.ndarray]

#: `rhs(t, y, step) -> dy`, the `RHS` shape plus the step index.
type StepRHS = Callable[[float, np.ndarray, int], np.ndarray]


@dataclass(frozen=True)
class ForceSources:
    surroundings: Surroundings
    thrust: Callable[[float], ModelOutput]
    drag: DragFn
    extra_forces: tuple[ExtraForce, ...] = ()
    #: `air_density(altitude)`; only needed when a canopy is open.
    air_density: Callable[[np.ndarray], np.ndarray] | None = None
    #: `thrust_at_altitude(t, altitude)`: if given, used instead of `thrust(t)` (a thrust that
    #: follows the ambient pressure).
    thrust_at_altitude: Callable[[float, np.ndarray], ModelOutput] | None = None


def total_force(
    sources: ForceSources,
    t: float,
    step: int,
    pos: np.ndarray,
    vel: np.ndarray,
    mass: np.ndarray,
    axis_from: Callable[[np.ndarray], np.ndarray],
    chute_cd_area: np.ndarray | None = None,
) -> np.ndarray:
    """`F = T + D + D_chute + m g + sum(extra)`. `axis_from(v_hat)` is the model's rocket axis,
    from the unit relative velocity. `chute_cd_area` is `C_D S` of the open canopies, `(N,)`."""
    air = sources.surroundings.at(t, pos)
    v_rel = vel - air.v_air
    speed = norm(v_rel)
    v_hat = direction(v_rel, speed)
    if sources.thrust_at_altitude is None:
        thrust_magnitude = sources.thrust(t)
    else:
        thrust_magnitude = sources.thrust_at_altitude(t, air.altitude)
    thrust = thrust_force(np.asarray(thrust_magnitude), axis_from(v_hat))
    drag_magnitude = np.asarray(sources.drag(t, air.altitude, speed))
    force = thrust + drag_vector(drag_magnitude, v_hat) + weight(mass, air.g)
    if chute_cd_area is not None:
        force = force + chute_drag_vector(
            air_density_at(sources, air.altitude), v_rel, chute_cd_area
        )
    for extra in sources.extra_forces:
        force = force + extra(t, step, pos, vel)
    return force


def air_density_at(sources: ForceSources, altitude: np.ndarray) -> np.ndarray:
    """The density of the air at `altitude`, from the model the canopy drag needs."""
    if sources.air_density is None:
        raise ModelError("a parachute is open but no air density model was given")
    return sources.air_density(altitude)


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
