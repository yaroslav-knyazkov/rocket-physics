"""`dynamics/models.py` -- L2: the `Dynamics` seam. A model of the rocket's motion answers a few
small questions for the step loop (`simulations/march.py`); everything else (surroundings, forces,
rail, events, parachutes, actuators) is shared (architecture-dof-ekf §3.1, §3.4).

`PointMass` is the model that exists today: seven columns `(pos, vel, mass)`, the rocket axis along
the velocity through the air, nothing to keep in shape after a step. `Planar` is a rigid rocket
held in the vertical plane of the rail (14 columns, `rigid_body.py`); `SixDof` is the same rocket
with nothing held.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Protocol

import numpy as np

from rocket_physics.dynamics.loads import RigidBodyModels
from rocket_physics.dynamics.rail import from_rail_state, rigid_from_rail_state
from rocket_physics.dynamics.rigid_body import (
    attitude_unit,
    check_damping_step,
    check_step_size,
    hold_in_plane,
    make_rigid_rhs,
    planar_sources,
    rigid_body_aux,
)
from rocket_physics.dynamics.translational import ForceSources, ModelOutput, StepRHS, make_point_rhs
from rocket_physics.types.state import State, planar_state, point_state, sixdof_state

#: `mass_flow_rate(t)`: the propellant mass flow (kg/s) at time `t`.
MassFlowRate = Callable[[float], ModelOutput]


class Dynamics(Protocol):
    """What the step loop needs to know about a model of the rocket's motion."""

    @property
    def layout(self) -> State:
        """The columns of one member's state vector."""

    def world(self, sources: ForceSources) -> ForceSources:
        """`sources` as this model sees them: a planar rocket feels only the wind in its plane,
        on the rail and off it."""

    def free_rhs(
        self,
        sources: ForceSources,
        mass_flow_rate: MassFlowRate,
        rail_direction: np.ndarray,
        chute_cd_area: np.ndarray | None,
    ) -> StepRHS:
        """The free-flight `dy/dt` of `(N, n_state)` states. `rail_direction` `(N, 3)` is the axis
        where the air gives none; `chute_cd_area` `(N,)` is `C_D S` of the open canopies."""

    def on_rail_state(self, r_rail: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
        """The full states `(N, n_state)` of members at `(s, s_dot, m)` on the rail."""

    def after_step(self, y: np.ndarray) -> np.ndarray:
        """Put an accepted step's states `(N, n_state)` back in shape (a unit quaternion, a held
        plane). Never called inside the stages of an RK4 step."""

    def at_rest(self, y: np.ndarray, mass: float, down: float) -> np.ndarray:
        """One member's state `(n_state,)` stopped where `y` is, at Down `down`, with `mass`."""

    def canopy_open(self, y: np.ndarray) -> np.ndarray:
        """One member's state `(n_state,)` as the first canopy opens: a rigid body continues as a
        point mass (no body rate)."""

    def check_step(self, sources: ForceSources, t: float, y: np.ndarray, dt: float) -> None:
        """Raise `ModelError` if a step of `dt` from states `y` at `t` is too long for the model's
        fastest motion."""

    def aux(
        self, sources: ForceSources, t: np.ndarray, y: np.ndarray, released: np.ndarray
    ) -> dict[str, np.ndarray]:
        """Per-sample outputs `(N, K)` of the model's loads (empty for the point mass).
        `released` `(N, K)` marks the samples after a canopy took the attitude away."""


def rest_state(layout: State, y: np.ndarray, mass: float, down: float) -> np.ndarray:
    """`y` of one member brought to rest: no velocity, no body rate (if the layout has one), the
    given `mass` and Down coordinate; everything else (position along the ground, attitude) kept."""
    columns = layout.slices
    rest = np.array(y, dtype=float)
    rest[columns["vel"]] = 0.0
    if "omega" in columns:
        rest[columns["omega"]] = 0.0
    rest[columns["mass"]] = mass
    rest[columns["pos"].start + 2] = down
    return rest


class PointMass:
    """A mass at a point: `m dv/dt = F`, the rocket axis along the velocity through the air
    (`translational.py`). Nothing to correct after a step."""

    _LAYOUT = point_state()

    @property
    def layout(self) -> State:
        return self._LAYOUT

    def world(self, sources: ForceSources) -> ForceSources:
        return sources

    def free_rhs(
        self,
        sources: ForceSources,
        mass_flow_rate: MassFlowRate,
        rail_direction: np.ndarray,
        chute_cd_area: np.ndarray | None,
    ) -> StepRHS:
        return make_point_rhs(sources, mass_flow_rate, rail_direction, chute_cd_area)

    def on_rail_state(self, r_rail: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
        return from_rail_state(r_rail, rail_direction)

    def after_step(self, y: np.ndarray) -> np.ndarray:
        return y

    def at_rest(self, y: np.ndarray, mass: float, down: float) -> np.ndarray:
        return rest_state(self.layout, y, mass, down)

    def canopy_open(self, y: np.ndarray) -> np.ndarray:
        return y

    def check_step(self, sources: ForceSources, t: float, y: np.ndarray, dt: float) -> None:
        """No oscillation to resolve."""

    def aux(
        self, sources: ForceSources, t: np.ndarray, y: np.ndarray, released: np.ndarray
    ) -> dict[str, np.ndarray]:
        return {}


class _RigidBody:
    """What planar and 6DOF share: a rigid rocket on the rail along `y_b = normal` (the rail
    plane's normal fixes the roll the rocket starts with), at rest, and under a canopy."""

    def __init__(self, rigid: RigidBodyModels, normal: np.ndarray, layout: State) -> None:
        self.rigid = rigid
        self.normal = np.asarray(normal, dtype=float)
        self._layout = layout

    @property
    def layout(self) -> State:
        return self._layout

    def on_rail_state(self, r_rail: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
        return rigid_from_rail_state(r_rail, rail_direction, self.normal, self.layout.n_state)

    def at_rest(self, y: np.ndarray, mass: float, down: float) -> np.ndarray:
        return rest_state(self.layout, y, mass, down)

    def canopy_open(self, y: np.ndarray) -> np.ndarray:
        released = np.array(y, dtype=float)
        released[self.layout.slices["omega"]] = 0.0
        return released

    def check_step(self, sources: ForceSources, t: float, y: np.ndarray, dt: float) -> None:
        check_step_size(sources, self.rigid, t, y, dt)
        check_damping_step(sources, self.rigid, t, y, dt, roll=False)


class Planar(_RigidBody):
    """A rigid rocket held in the vertical plane of unit normal `normal` (the rail plane): three
    degrees of freedom, two of position and the pitch angle. It is the 6DOF state and loads with
    the force, the moment and the rate projected onto the plane (`rigid_body.py`), so the two
    models share every equation. On the rail the axis is the rail; under a canopy the member is a
    point mass."""

    def __init__(self, rigid: RigidBodyModels, normal: np.ndarray) -> None:
        super().__init__(rigid, normal, planar_state())

    def world(self, sources: ForceSources) -> ForceSources:
        return planar_sources(sources, self.normal)

    def free_rhs(
        self,
        sources: ForceSources,
        mass_flow_rate: MassFlowRate,
        rail_direction: np.ndarray,
        chute_cd_area: np.ndarray | None,
    ) -> StepRHS:
        return make_rigid_rhs(
            sources, self.rigid, mass_flow_rate, rail_direction, chute_cd_area, self.normal
        )

    def after_step(self, y: np.ndarray) -> np.ndarray:
        return hold_in_plane(y, self.normal)

    def aux(
        self, sources: ForceSources, t: np.ndarray, y: np.ndarray, released: np.ndarray
    ) -> dict[str, np.ndarray]:
        return rigid_body_aux(sources, self.rigid, t, y, released, self.normal)


class SixDof(_RigidBody):
    """A rigid rocket with the full six degrees of freedom: the Euler equation
    `I domega/dt = M - omega x (I omega)` with every moment of `loads.py` (restoring, damping,
    roll, thrust offset, jet damping, actuators), the wind in all three components, nothing
    projected. `normal` is the rail plane's normal: on the rail `y_b = normal`, which fixes the
    roll angle at rail exit. `actuator_columns` is the width of the actuator states after
    `omega` (reaction wheels; see `actuators/rigid_body.attach_actuator`). Under a canopy the
    member is a point mass (decision D8)."""

    def __init__(
        self, rigid: RigidBodyModels, normal: np.ndarray, actuator_columns: int = 0
    ) -> None:
        base = sixdof_state()
        layout = (
            base
            if actuator_columns == 0
            else State(
                kind="6dof",
                fields=(*base.fields, ("actuator", actuator_columns)),
                n_state=base.n_state + actuator_columns,
            )
        )
        super().__init__(rigid, normal, layout)

    def world(self, sources: ForceSources) -> ForceSources:
        return sources

    def free_rhs(
        self,
        sources: ForceSources,
        mass_flow_rate: MassFlowRate,
        rail_direction: np.ndarray,
        chute_cd_area: np.ndarray | None,
    ) -> StepRHS:
        return make_rigid_rhs(sources, self.rigid, mass_flow_rate, rail_direction, chute_cd_area)

    def after_step(self, y: np.ndarray) -> np.ndarray:
        return attitude_unit(y)

    def check_step(self, sources: ForceSources, t: float, y: np.ndarray, dt: float) -> None:
        check_step_size(sources, self.rigid, t, y, dt)
        check_damping_step(sources, self.rigid, t, y, dt)

    def aux(
        self, sources: ForceSources, t: np.ndarray, y: np.ndarray, released: np.ndarray
    ) -> dict[str, np.ndarray]:
        return rigid_body_aux(sources, self.rigid, t, y, released)
