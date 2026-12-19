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
from rocket_physics.dynamics.surroundings import Surroundings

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


def total_force(
    sources: ForceSources,
    t: float,
    step: int,
    pos: np.ndarray,
    vel: np.ndarray,
    mass: np.ndarray,
    axis_from: Callable[[np.ndarray], np.ndarray],
) -> np.ndarray:
    """`F = T + D + m g + sum(extra)`. `axis_from(v_hat)` is the model's rocket axis, from the
    unit relative velocity."""
    air = sources.surroundings.at(t, pos)
    v_rel = vel - air.v_air
    speed = norm(v_rel)
    v_hat = direction(v_rel, speed)
    thrust = thrust_force(np.asarray(sources.thrust(t)), axis_from(v_hat))
    drag_magnitude = np.asarray(sources.drag(t, air.altitude, speed))
    force = thrust + drag_vector(drag_magnitude, v_hat) + weight(mass, air.g)
    for extra in sources.extra_forces:
        force = force + extra(t, step, pos, vel)
    return force


def make_point_rhs(
    sources: ForceSources,
    mass_flow_rate: Callable[[float], ModelOutput],
    rail_direction: np.ndarray,
) -> StepRHS:
    """The free-flight RHS of the point mass, axis `x_r` along the unit relative velocity.
    `rail_direction` is `(N, 3)` and only used where `v_rel` vanishes."""

    def rhs(t: float, y: np.ndarray, step: int) -> np.ndarray:
        pos, vel, mass = y[:, 0:3], y[:, 3:6], y[:, 6]
        force = total_force(
            sources, t, step, pos, vel, mass, lambda v_hat: point_mass_axis(v_hat, rail_direction)
        )
        dy = np.empty_like(y)
        dy[:, 0:3] = vel
        dy[:, 3:6] = force / mass[:, np.newaxis]
        dy[:, 6] = -np.asarray(mass_flow_rate(t))
        return dy

    return rhs
