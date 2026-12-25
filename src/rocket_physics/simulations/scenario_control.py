"""`simulations/scenario_control.py` -- L3: the control loop a `Scenario` asks for.

`[control]` gives the clock (`sample_rate_hz`, `latency`) and the sensors, `[airbrake]` the brake.
The law picks the controller: `airbrake-target-apogee` (`control/target_apogee.py`) or
`airbrake-fixed`. Your own controller and actuator replace them:

    run_flight_from_scenario(scenario, registry, controller=my_law, actuator=MyBrake())

`my_law(estimate) -> command` sees only a `VerticalEstimate` (height, speed and their spread);
`MyBrake` is any `Actuator` that makes a force and no moment (`actuators/interface.py`).

Things to know when you bring your own:

- `my_law` must return the command. Returning nothing is refused (a forgotten `return`).
- The command reaches `MyBrake.command` as `my_law` gave it, unclipped: keep it in range yourself.
- `MyBrake.loads(...).force` has shape `(1, 3)`, North East Down. Anything else is refused.
- The loop follows the climb only. At the first controller start with an estimated speed <= 0
  after climbing, it sends command 0 once, also to `MyBrake`, and then goes silent.
- `MyBrake.reset()` is called when a flight starts, so one object may serve many flights. An
  actuator that remembers nothing between steps may leave it out.
- The filter assumes the rail elevation for the whole climb (`estimation/vertical.py`): with wind
  on a tilted rail its speed error is large and the controller's apogee misses by some metres.
"""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np

from rocket_physics.actuators.airbrake import AirbrakeActuator
from rocket_physics.actuators.interface import Actuator
from rocket_physics.actuators.point_mass import point_mass_force
from rocket_physics.config.scenario import Scenario
from rocket_physics.control.target_apogee import CoastModel, TargetApogee
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.surroundings import Surroundings
from rocket_physics.errors import ConfigError
from rocket_physics.estimation.vertical import VerticalEstimate
from rocket_physics.models.aerodynamics.airbrake import AirbrakeDrag
from rocket_physics.models.protocols import FlowState
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.models.sensors.noisy import NoisySensor, sensor_rng
from rocket_physics.simulations.control_loop import FlightControl, VerticalSensing
from rocket_physics.simulations.scenario_models import ScenarioModels, build_airbrake_drag
from rocket_physics.types.frames import LaunchFrame

Controller = Callable[[VerticalEstimate], float]


def control_from_scenario(
    scenario: Scenario,
    models: ScenarioModels,
    registry: ModelRegistry,
    frame: LaunchFrame,
    controller: Controller | None = None,
    actuator: Actuator | None = None,
) -> FlightControl | None:
    """The loop of the scenario, or None for a flight with no control (`open-loop` and nothing
    of your own given)."""
    spec = scenario.control
    if not spec.controlled and controller is None and actuator is None:
        return None
    surroundings = Surroundings(frame, models.gravity, models.air_velocity)
    brake = (
        None
        if scenario.airbrake is None
        else build_airbrake_drag(scenario, registry, models.atmosphere)
    )
    if actuator is None:
        actuator = _airbrake(scenario, brake)
    coast_model = None
    if brake is not None and (spec.law == "airbrake-target-apogee" or spec.start_ahead):
        coast_model = _coast_model(scenario, models, brake)
    if controller is None:
        controller = _law(scenario, coast_model)

    site = scenario.site
    rail = rail_direction_ned(site.rail_elevation, site.rail_azimuth)
    sensing = VerticalSensing(
        surroundings,
        models.atmosphere,
        rail[np.newaxis],
        NoisySensor(spec.accelerometer, sensor_rng(scenario.seed, "accelerometer")),
        NoisySensor(spec.barometer, sensor_rng(scenario.seed, "barometer")),
    )
    return FlightControl(
        controller,
        actuator,
        point_mass_force(actuator),
        sensing,
        spec,
        start_time=spec.gains.get("start_time", scenario.motor.burn_time),
        assumed_elevation=math.radians(site.rail_elevation),
        coast_model=coast_model if spec.start_ahead else None,
    )


def _airbrake(scenario: Scenario, brake: AirbrakeDrag | None) -> AirbrakeActuator:
    if brake is None or scenario.airbrake is None:
        raise ConfigError("the control law needs an [airbrake] block (or an actuator of your own)")
    return AirbrakeActuator(
        brake,
        scenario.rocket.reference_area,
        scenario.airbrake.max_rate,
        scenario.airbrake.max_extension,
    )


def _law(scenario: Scenario, coast_model: CoastModel | None) -> Controller:
    gains = scenario.control.gains
    if scenario.control.law == "airbrake-fixed":
        return lambda estimate: gains["extension"]
    if coast_model is None:
        raise ConfigError("the control law needs an [airbrake] block (or a controller of your own)")
    return TargetApogee(gains["target_apogee"], coast_model)


def _coast_model(scenario: Scenario, models: ScenarioModels, brake: AirbrakeDrag) -> CoastModel:
    """What the flight computer knows about the rocket after burnout: its dry mass, the air at a
    height above the pad, the drag of the body plus the brake."""
    assert scenario.airbrake is not None
    pad = scenario.site.elevation

    def air(height: float):
        return models.atmosphere.state(np.array([pad + height]))

    def speed_of_sound(height: float) -> float:
        sound = air(height).speed_of_sound
        return math.inf if sound is None else float(sound[0])  # inf: Mach 0, a flat drag

    def drag_coefficient(mach: float, extension: float) -> float:
        flow = FlowState(mach=np.array([mach]), angle_of_attack=np.zeros(1))
        body = models.body.drag_coefficient(np.array([mach]))
        return float((body + brake.increment(flow, np.array([extension])))[0])

    return CoastModel(
        mass=scenario.rocket.dry_mass,
        reference_area=scenario.rocket.reference_area,
        gravity=float(models.gravity.magnitude(np.array([pad]))[0]),
        max_extension=scenario.airbrake.max_extension,
        density=lambda height: float(air(height).density[0]),
        speed_of_sound=speed_of_sound,
        drag_coefficient=drag_coefficient,
    )
