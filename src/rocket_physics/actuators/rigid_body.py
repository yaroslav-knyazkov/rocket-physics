"""An actuator in the flight of a rigid body (planar, 6DOF): its force acts at the centre of mass
and its moment turns the body, so both go into the loads of `dynamics/loads.py`.

`rigid_body_loads(actuator)` is the counterpart of `point_mass_force`. The actuator is told the
true state of the rocket, now with the attitude, the body rate and the angle of attack filled in.
An actuator with a state of its own (reaction wheels) reads it from the columns of the state
vector after `omega`: `state_columns` says which of them are its own (all of them by default).

Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.actuators.interface import Actuator, Loads, VehicleState
from rocket_physics.dynamics.loads import ActuatorLoads, BodyContext
from rocket_physics.errors import ModelError


def rigid_body_loads(actuator: Actuator, state_columns: slice = slice(None)) -> ActuatorLoads:
    """`loads(context) -> Loads`: the force (NED) and moment (body axes) the actuator makes in its
    present state. `state_columns` picks its columns out of `BodyContext.actuator_state`."""

    def loads(context: BodyContext) -> Loads:
        air = context.air
        if air.state is None:
            raise ModelError("an actuator needs the flight to have an atmosphere")
        vehicle = VehicleState(
            t=context.t,
            velocity_air=air.v_rel,
            mass=context.mass,
            density=np.asarray(air.state.density),
            mach=context.mach,
            alpha=context.flow.alpha_t,
            attitude=context.quat,
            rate=context.omega,
        )
        state = context.actuator_state[:, state_columns]
        if state.shape[-1] == 0:
            state = actuator.initial_state(vehicle)
        return actuator.loads(vehicle, state)

    return loads
