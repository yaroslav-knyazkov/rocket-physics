"""An actuator in the flight of the point mass: its force is one of the extra forces, so the
equations of the flight do not change.

The point mass cannot turn, so an actuator that makes a moment is refused, and so is a force
across the rocket axis (only gravity may leave the axis; `total_force` checks it). The flight does
not integrate an actuator state (wheels need the rotation run), so the actuator must have none. The
actuator is told the true state of the rocket: the air the force evaluation has worked out (so
the flight needs an atmosphere), and the mass.

Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.actuators.interface import Actuator, VehicleState
from rocket_physics.dynamics.translational import Air, ExtraForce
from rocket_physics.errors import ConfigError, ModelError


def point_mass_force(actuator: Actuator) -> ExtraForce:
    """`extra(t, step, pos, vel, mass, air)`: the force the actuator makes in its present state."""
    if actuator.makes_moment:
        raise ConfigError(
            "the point mass cannot turn: an actuator that makes a moment needs the rotation run"
        )

    def force(
        t: float, step: int, pos: np.ndarray, vel: np.ndarray, mass: np.ndarray, air: Air
    ) -> np.ndarray:
        if air.state is None:
            raise ModelError("an actuator needs the flight to have an atmosphere")
        if air.state.speed_of_sound is None:
            mach = np.zeros_like(air.speed)  # a flat drag; the scenario checks this is allowed
        else:
            mach = air.speed / air.state.speed_of_sound
        vehicle = VehicleState(
            t=t,
            velocity_air=air.v_rel,
            mass=mass,
            density=np.asarray(air.state.density),
            mach=mach,
            alpha=np.zeros_like(air.speed),
        )
        actuator_state = actuator.initial_state(vehicle)
        if actuator_state.size:
            raise ConfigError("the flight does not integrate an actuator state")
        return actuator.loads(vehicle, actuator_state).force

    return force
