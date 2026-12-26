"""`simulations/flight_history.py` -- L3: the aerodynamic and force histories of a finished flight.

The run does not store drag, Mach or dynamic pressure; they are worked out afterwards by asking
the same models the flight used (`simulations/scenario_models.py`, `dynamics/parachute.py`) at
every stored sample. So the history cannot disagree with the flight, and there is no second drag
formula.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.axis import norm
from rocket_physics.dynamics.parachute import chute_drag_vector
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.errors import ConfigError
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.simulations.scenario_models import resolve_scenario_models
from rocket_physics.types.results import SimulationResult

#: The series of a rigid-body run (`dynamics/rigid_body.py::rigid_body_aux`) the history carries.
BODY_AUX = (
    "alpha",
    "beta",
    "alpha_total",
    "x_cg",
    "x_cp",
    "static_margin",
    "pitch_moment",
    "pitch_rate",
)


@dataclass(frozen=True)
class FlightHistory:
    """One value per stored sample `t` (s), for the single member of a scenario flight.

    `altitude` is above sea level, `height` above the pad, `speed` over the ground and
    `air_speed` through the air (they differ in wind). `drag` and `drag_coefficient` are those of
    the bare body; `chute_drag` is the drag of the open canopies on top, zero until one opens, so
    the total is `drag + chute_drag` plus `actuator_force`, the size of the force of the actuator
    of a controlled flight (an air brake's drag; zero without control) as the flight used it at
    the start of the step from each sample. `mach` is NaN if the atmosphere has no speed of sound.
    `acceleration` is the size of the ground acceleration, from the stored velocity (central
    differences) up to touch-down, zero after: it includes gravity, an accelerometer would read
    it without."""

    t: np.ndarray
    altitude: np.ndarray
    height: np.ndarray
    speed: np.ndarray
    air_speed: np.ndarray
    mach: np.ndarray
    dynamic_pressure: np.ndarray
    drag_coefficient: np.ndarray
    drag: np.ndarray
    chute_drag: np.ndarray
    actuator_force: np.ndarray
    thrust: np.ndarray
    mass: np.ndarray
    acceleration: np.ndarray
    #: What a rigid body adds (the `BODY_AUX` series of the trajectory, as the loads computed
    #: them in the run); empty for the point mass. NaN after a canopy took the attitude.
    body: dict[str, np.ndarray] = field(default_factory=dict)

    def to_dict(self) -> dict[str, list[float]]:
        series = {name: array for name, array in vars(self).items() if name != "body"}
        return {name: array.tolist() for name, array in {**series, **self.body}.items()}


def flight_history(
    scenario: Scenario, registry: ModelRegistry, result: SimulationResult
) -> FlightHistory:
    """The history of `result`, which must be a flight of `scenario`."""
    models = resolve_scenario_models(scenario, registry)
    trajectory = result.trajectory
    if trajectory.frame is None:
        raise ConfigError("the trajectory has no launch frame, so it is not a scenario flight")
    t = trajectory.t
    pos, vel = trajectory.y[0, :, 0:3], trajectory.y[0, :, 3:6]

    air = Surroundings(trajectory.frame, models.gravity, models.air_velocity).at(t, pos)
    v_rel = vel - air.v_air
    air_speed = norm(v_rel)
    flow = models.body.flow(air.altitude, air_speed)
    chute = chute_drag_vector(
        models.air_density(air.altitude), v_rel, trajectory.aux["chute_cd_area"][0]
    )
    if models.thrust_at_altitude is None:
        thrust = np.asarray(models.thrust(t))
    else:  # pressure-corrected motor; it takes an array of times too
        thrust = np.asarray(models.thrust_at_altitude(t, air.altitude))  # type: ignore[arg-type]
    return FlightHistory(
        t=t,
        altitude=air.altitude,
        height=air.altitude - air.altitude[0],
        speed=norm(vel),
        air_speed=air_speed,
        mach=flow.mach,
        dynamic_pressure=flow.dynamic_pressure,
        drag_coefficient=flow.drag_coefficient,
        drag=flow.drag,
        chute_drag=norm(chute),
        actuator_force=trajectory.aux.get("actuator_force", np.zeros((1, t.size)))[0],
        thrust=thrust * np.ones_like(t),
        mass=trajectory.y[0, :, 6],
        acceleration=_acceleration(t, vel, result),
        body={name: trajectory.aux[name][0] for name in BODY_AUX if name in trajectory.aux},
    )


def _acceleration(t: np.ndarray, vel: np.ndarray, result: SimulationResult) -> np.ndarray:
    """Size of `dv/dt` over the flying samples. The jump to rest at touch-down is not an
    acceleration of the flight, so the samples after it are left out (and are zero)."""
    landing = result.landings[0]
    flying = t <= landing.time if landing is not None else np.ones(t.shape, dtype=bool)
    acceleration = np.zeros_like(t)
    if np.count_nonzero(flying) > 1:
        acceleration[flying] = norm(np.gradient(vel[flying], t[flying], axis=0))
    return acceleration
