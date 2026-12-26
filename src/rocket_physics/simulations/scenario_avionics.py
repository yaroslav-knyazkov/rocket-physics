"""`simulations/scenario_avionics.py` -- L3: the avionics loop a `Scenario` asks for.

`[avionics]` gives the sensors (`[avionics.imu]`, `.barometer`, `.gps`, `.magnetometer`) and the
estimator (`[avionics.ekf]`); a sensor with no block is not fitted. The loop runs in a flight of any
model (`dynamics = "point" | "planar" | "6dof"`) and the library ships no controller:

    run_flight_from_scenario(scenario, registry, consumer=my_law, actuator=MyBrake())

`my_law(estimate) -> command | None` sees a `NavEstimate` (the state of the IMU point, `to_cg` moves
it to the centre of mass); the command goes to `MyBrake.command` after `avionics.consumer_latency`.
The actuator makes a force (a point mass) or a force and a moment (planar, 6DOF) and keeps no state
of its own here; wheels with a state are built by hand (`actuators/rigid_body.py::attach_actuator`).
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np

from rocket_physics.actuators.interface import Actuator
from rocket_physics.actuators.point_mass import point_mass_force
from rocket_physics.actuators.rigid_body import attach_actuator
from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.models import Dynamics, Planar, SixDof
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.errors import ConfigError
from rocket_physics.simulations.avionics.loop import Avionics, Consumer
from rocket_physics.simulations.avionics.sensing import Sensing
from rocket_physics.simulations.scenario_models import ScenarioModels
from rocket_physics.types.frames import LaunchFrame


def avionics_from_scenario(
    scenario: Scenario,
    models: ScenarioModels,
    dynamics: Dynamics,
    frame: LaunchFrame,
    consumer: Consumer | None = None,
    actuator: Actuator | None = None,
) -> tuple[Avionics | None, Dynamics]:
    """The loop of the scenario (None without an `[avionics]` block) and the dynamics to fly: a
    rigid body takes the actuator through its loads, so it comes back with the actuator attached."""
    spec = scenario.avionics
    if spec is None:
        if consumer is not None:
            raise ConfigError("a consumer needs an [avionics] block (the estimate it reads)")
        return None, dynamics
    site = scenario.site
    rail = rail_direction_ned(site.rail_elevation, site.rail_azimuth)
    surroundings = Surroundings(frame, models.gravity, models.air_velocity)
    pad_altitude = float(surroundings.altitude(np.zeros((1, 3)))[0])
    holder: list[Avionics] = []

    def gravity_at_height(height: float) -> float:
        return float(models.gravity.magnitude(np.array([pad_altitude + height]))[0])

    burn_time = scenario.motor.burn_time
    sensing = Sensing(
        spec,
        scenario.seed,
        dynamics,
        surroundings,
        models.atmosphere,
        rail[np.newaxis],
        _centre_of_mass(scenario, dynamics),
        burning=lambda t: t < burn_time,
        released=lambda: bool(holder) and holder[0].attitude_released(),
    )
    force = None
    if actuator is not None:
        if isinstance(dynamics, Planar | SixDof):
            dynamics = type(dynamics)(
                attach_actuator(dynamics.rigid, "avionics", actuator, 0), dynamics.normal
            )
        else:
            force = point_mass_force(actuator)
    loop = Avionics(
        spec,
        sensing,
        gravity_at_height=gravity_at_height,
        consumer=consumer,
        actuator=actuator,
        force=force,
    )
    holder.append(loop)
    return loop, dynamics


def _centre_of_mass(scenario: Scenario, dynamics: Dynamics) -> Callable[[np.ndarray], np.ndarray]:
    """`x_cg(mass)`, metres aft of the nose tip: the mass properties of a rigid body, the same
    formula (`eq:mass:cg-of-mass`) for the point mass."""
    if isinstance(dynamics, Planar | SixDof):
        return dynamics.rigid.mass.centre_of_mass
    dry, propellant = scenario.rocket.dry_mass, scenario.motor.propellant_mass

    def centre_of_mass(mass: np.ndarray) -> np.ndarray:
        burnt = np.clip(np.asarray(mass, dtype=float) - dry, 0.0, propellant)
        return (dry * scenario.rocket.cg_dry + burnt * scenario.motor.propellant_station) / (
            dry + burnt
        )

    return centre_of_mass
