"""An actuator in the flight of the point mass: its force is one of the extra forces, so the
equations of the flight do not change.

The point mass cannot turn, so an actuator that makes a moment is refused. The flight does not
integrate an actuator state (wheels need the rotation run), so the actuator must have none. The
mass of the rocket is not known to an extra force: `VehicleState.mass` is NaN here.

Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.actuators.interface import Actuator, VehicleState
from rocket_physics.dynamics.axis import norm
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.dynamics.translational import ExtraForce
from rocket_physics.errors import ConfigError
from rocket_physics.models.protocols import AtmosphereModel


def point_mass_force(
    actuator: Actuator, surroundings: Surroundings, atmosphere: AtmosphereModel
) -> ExtraForce:
    """`extra(t, step, pos, vel)`: the force the actuator makes in its present state."""
    if actuator.makes_moment:
        raise ConfigError(
            "the point mass cannot turn: an actuator that makes a moment needs the rotation run"
        )

    def force(t: float, step: int, pos: np.ndarray, vel: np.ndarray) -> np.ndarray:
        air = surroundings.at(t, pos)
        velocity_air = vel - air.v_air
        state = atmosphere.state(air.altitude)
        speed = norm(velocity_air)
        if state.speed_of_sound is None:
            mach = np.zeros_like(speed)  # a flat drag; the scenario checks this is allowed
        else:
            mach = speed / state.speed_of_sound
        vehicle = VehicleState(
            t=t,
            velocity_air=velocity_air,
            mass=np.full_like(speed, np.nan),
            density=np.asarray(state.density),
            mach=mach,
            alpha=np.zeros_like(speed),
        )
        actuator_state = actuator.initial_state(vehicle)
        if actuator_state.size:
            raise ConfigError("the flight does not integrate an actuator state")
        return actuator.loads(vehicle, actuator_state).force

    return force
