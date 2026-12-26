"""An actuator in the flight of a rigid body (planar, 6DOF): its force acts at the centre of mass
and its moment turns the body, so both go into the loads of `dynamics/loads.py`.

`rigid_body_loads(actuator)` is the counterpart of `point_mass_force`. The actuator is told the
true state of the rocket, now with the attitude, the body rate and the angle of attack filled in.
An actuator with a state of its own (reaction wheels) reads it from the columns of the state
vector after `omega`: `state_columns` says which of them are its own (all of them by default),
and `rigid_body_state_rate` gives the derivative the flight integrates for them.

`attach_actuator` does both for an actuator written for one rocket (`PerMember`).

Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

from dataclasses import replace
from typing import Any

import numpy as np

from rocket_physics.actuators.interface import Actuator, Loads, VehicleState
from rocket_physics.dynamics.loads import (
    ActuatorLoads,
    ActuatorStateRate,
    BodyContext,
    RigidBodyModels,
)
from rocket_physics.errors import ModelError


def _vehicle(context: BodyContext) -> VehicleState:
    air = context.air
    if air.state is None:
        raise ModelError("an actuator needs the flight to have an atmosphere")
    return VehicleState(
        t=context.t,
        velocity_air=air.v_rel,
        mass=context.mass,
        density=np.asarray(air.state.density),
        mach=context.mach,
        alpha=context.flow.alpha_t,
        attitude=context.quat,
        rate=context.omega,
    )


def rigid_body_loads(actuator: Actuator, state_columns: slice = slice(None)) -> ActuatorLoads:
    """`loads(context) -> Loads`: the force (NED) and moment (body axes) the actuator makes in its
    present state. `state_columns` picks its columns out of `BodyContext.actuator_state`."""

    def loads(context: BodyContext) -> Loads:
        vehicle = _vehicle(context)
        state = context.actuator_state[:, state_columns]
        if state.shape[-1] == 0:
            state = actuator.initial_state(vehicle)
        return actuator.loads(vehicle, state)

    return loads


def rigid_body_state_rate(
    actuator: Actuator, state_columns: slice = slice(None)
) -> ActuatorStateRate:
    """`rate(context) -> (N, m)`: the derivative of the actuator's own columns, to integrate with
    the body."""

    def rate(context: BodyContext) -> np.ndarray:
        state = context.actuator_state[:, state_columns]
        return np.asarray(actuator.state_rate(_vehicle(context), state), dtype=float)

    return rate


class PerMember:
    """Lets an actuator written for one rocket (wheels: `(3,)` vectors) serve a batch of members:
    each member is shown to it alone and the answers are stacked."""

    def __init__(self, actuator: Actuator) -> None:
        self._actuator = actuator
        self.makes_moment = actuator.makes_moment
        self.max_step = actuator.max_step

    def command(self, t: float, value: Any) -> None:
        self._actuator.command(t, value)

    def reset(self) -> None:
        reset = getattr(self._actuator, "reset", None)
        if reset is not None:
            reset()

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.stack(
            [self._actuator.initial_state(_member(vehicle, i)) for i in range(_count(vehicle))]
        )

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.stack(
            [
                self._actuator.state_rate(_member(vehicle, i), state[i])
                for i in range(_count(vehicle))
            ]
        )

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        each = [self._actuator.loads(_member(vehicle, i), state[i]) for i in range(_count(vehicle))]
        return Loads(
            force=np.stack([load.force for load in each]),
            moment=np.stack([load.moment for load in each]),
        )


def _count(vehicle: VehicleState) -> int:
    return int(np.shape(vehicle.velocity_air)[0])


def _member(vehicle: VehicleState, i: int) -> VehicleState:
    def at(value: np.ndarray | None) -> np.ndarray | None:
        return None if value is None else np.asarray(value)[i]

    return VehicleState(
        t=vehicle.t,
        velocity_air=np.asarray(vehicle.velocity_air)[i],
        mass=np.asarray(vehicle.mass)[i],
        density=np.asarray(vehicle.density)[i],
        mach=np.asarray(vehicle.mach)[i],
        alpha=np.asarray(vehicle.alpha)[i],
        attitude=at(vehicle.attitude),
        rate=at(vehicle.rate),
    )


def attach_actuator(
    rigid: RigidBodyModels, name: str, actuator: Actuator, n_states: int, first_column: int = 0
) -> RigidBodyModels:
    """`rigid` with `actuator` added: its loads, and its `n_states` columns of the state vector
    (after `omega`, from `first_column` of them). Attach actuators in the order of their columns.
    The flight's state needs `SixDof(rigid, normal, actuator_columns=total)`. For wheels, the
    body inertia of `rigid` must be the one without the wheels' spin inertia."""
    one = PerMember(actuator)
    columns = slice(first_column, first_column + n_states)
    return replace(
        rigid,
        actuators={**rigid.actuators, name: rigid_body_loads(one, columns)},
        actuator_state_rates=(*rigid.actuator_state_rates, rigid_body_state_rate(one, columns)),
    )
