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
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.dynamics.loads import RigidBodyModels
from rocket_physics.dynamics.planar_body import (
    PlaneFrame,
    StepCache,
    check_planar_step,
    evaluate_shared,
    fast_hold_in_plane,
    make_planar_rhs,
)
from rocket_physics.dynamics.rail import from_rail_state, rigid_from_rail_state
from rocket_physics.dynamics.rigid_body import (
    attitude_unit,
    check_rigid_step,
    hold_in_plane,
    make_rigid_rhs,
    planar_sources,
    rigid_body_aux,
)
from rocket_physics.dynamics.translational import ForceSources, ModelOutput, StepRHS, make_point_rhs
from rocket_physics.dynamics.zero_roll import zero_roll_axes, zero_roll_rate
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

    def body_axes(
        self,
        y: np.ndarray,
        dy: np.ndarray,
        v_rel: np.ndarray,
        rail_direction: np.ndarray,
        on_rail: np.ndarray,
        released: np.ndarray,
    ) -> BodyKinematics:
        """The attitude and rotation of the members for their sensors: states `y` and their rates
        `dy` `(N, n_state)`, velocity through the air `v_rel` `(N, 3)`, `on_rail` and `released`
        (a canopy took the attitude away) `(N,)`. Where the model has no attitude (the point
        mass, a member under a canopy, a member on the rail) it is the zero-roll frame."""


@dataclass(frozen=True)
class BodyKinematics:
    """`R` `(N, 3, 3)` body -> NED, the body rate `omega` and its derivative `alpha` `(N, 3)` in
    body axes (zero where the model has no angular acceleration)."""

    R: np.ndarray
    omega: np.ndarray
    alpha: np.ndarray


def zero_roll_kinematics(
    dy: np.ndarray,
    v_rel: np.ndarray,
    rail_direction: np.ndarray,
    pinned: np.ndarray,
    fallback_normal: np.ndarray,
) -> BodyKinematics:
    """The zero-roll frame and its rate (`zero_roll.py`); `dy[:, 3:6]` is the acceleration."""
    return BodyKinematics(
        zero_roll_axes(v_rel, rail_direction, pinned, fallback_normal),
        zero_roll_rate(v_rel, dy[:, 3:6], rail_direction, pinned, fallback_normal),
        np.zeros_like(v_rel),
    )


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

    def __init__(self, rail_normal: np.ndarray | None = None) -> None:
        """`rail_normal` is the horizontal `y_b` of the zero-roll frame of a vertical flight
        (`rail_plane_normal`); only the sensors use it."""
        self._rail_normal = (
            np.array([0.0, 1.0, 0.0]) if rail_normal is None else np.asarray(rail_normal, float)
        )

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

    def body_axes(
        self,
        y: np.ndarray,
        dy: np.ndarray,
        v_rel: np.ndarray,
        rail_direction: np.ndarray,
        on_rail: np.ndarray,
        released: np.ndarray,
    ) -> BodyKinematics:
        return zero_roll_kinematics(dy, v_rel, rail_direction, on_rail, self._rail_normal)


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
        check_rigid_step(sources, self.rigid, t, y, dt, roll=False)

    def body_axes(
        self,
        y: np.ndarray,
        dy: np.ndarray,
        v_rel: np.ndarray,
        rail_direction: np.ndarray,
        on_rail: np.ndarray,
        released: np.ndarray,
    ) -> BodyKinematics:
        """The state's attitude and rate, `alpha = d omega/dt` from `dy`; a member whose canopy
        took the attitude away (decision D8) follows the zero-roll frame of the air instead."""
        columns = self.layout.slices
        kinematics = BodyKinematics(
            rotation_matrix(y[:, columns["quat"]]),
            y[:, columns["omega"]],
            dy[:, columns["omega"]],
        )
        if not released.any():
            return kinematics
        free = zero_roll_kinematics(dy, v_rel, rail_direction, on_rail, self.normal)
        held = released[:, np.newaxis]
        return BodyKinematics(
            np.where(held[..., np.newaxis], free.R, kinematics.R),
            np.where(held, free.omega, kinematics.omega),
            np.where(held, free.alpha, kinematics.alpha),
        )


class Planar(_RigidBody):
    """A rigid rocket held in the vertical plane of unit normal `normal` (the rail plane): three
    degrees of freedom, two of position and the pitch angle. It is the 6DOF state and loads with
    the force, the moment and the rate projected onto the plane (`rigid_body.py`), so the two
    models share every equation. On the rail the axis is the rail; under a canopy the member is a
    point mass."""

    def __init__(
        self, rigid: RigidBodyModels, normal: np.ndarray, *, reference: bool = False
    ) -> None:
        """`reference=True` keeps the plane-locked 6DOF right-hand side (the same equations
        through the full 3D loads); the default is the dedicated planar one
        (`planar_body.py`), equal to it to round-off and several times faster."""
        super().__init__(rigid, normal, planar_state())
        self.reference = reference
        self._frame = PlaneFrame(self.normal)
        self._cache = StepCache()

    def world(self, sources: ForceSources) -> ForceSources:
        return planar_sources(sources, self.normal)

    def free_rhs(
        self,
        sources: ForceSources,
        mass_flow_rate: MassFlowRate,
        rail_direction: np.ndarray,
        chute_cd_area: np.ndarray | None,
    ) -> StepRHS:
        if self.reference:
            return make_rigid_rhs(
                sources, self.rigid, mass_flow_rate, rail_direction, chute_cd_area, self.normal
            )
        return make_planar_rhs(
            sources,
            self.rigid,
            mass_flow_rate,
            rail_direction,
            chute_cd_area,
            self._frame,
            self._cache,
        )

    def check_step(self, sources: ForceSources, t: float, y: np.ndarray, dt: float) -> None:
        if self.reference or not self._frame.valid:
            super().check_step(sources, t, y, dt)
            return
        shared = evaluate_shared(sources, self.rigid, t, y)
        self._cache.put(sources, t, y, shared)
        check_planar_step(self.rigid, shared, t, dt)

    def after_step(self, y: np.ndarray) -> np.ndarray:
        if self.reference:
            return hold_in_plane(y, self.normal)
        return fast_hold_in_plane(self._frame, y)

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
        check_rigid_step(sources, self.rigid, t, y, dt)

    def aux(
        self, sources: ForceSources, t: np.ndarray, y: np.ndarray, released: np.ndarray
    ) -> dict[str, np.ndarray]:
        return rigid_body_aux(sources, self.rigid, t, y, released)
