"""`simulations/flight.py` -- L3: one flight of the point mass or a rigid rocket (planar, 6DOF),
with the launch rail and, if the scenario has them, parachutes (architecture-eci-frames §6.5, §6.6;
architecture-dof-ekf §5; parachute.tex).

`simulations/march.py` runs the steps. A member stops at the ground: it is located by bisection,
rests at the landing point, and the run ends once every member has landed, so the trajectory may
be shorter than `t_grid`.

`run_flight` is pure: model callables and an initial state in, a `SimulationResult` out.
`run_flight_from_scenario` is the thin wrapper `simulations/registry.py` registers as `"flight"`;
a flight starts at ignition, at rest on the pad, on the site's rail.
"""

from __future__ import annotations

import math
import warnings
from collections.abc import Callable, Mapping, Sequence
from dataclasses import replace
from typing import Literal, Protocol

import numpy as np

import rocket_physics
from rocket_physics.actuators.interface import Actuator
from rocket_physics.config.recovery import Parachute
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.schema_version import CURRENT_SCHEMA_VERSION
from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.dynamics.axis import direction, norm, point_mass_axis
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.models import Dynamics, PointMass
from rocket_physics.dynamics.rail import starts_on_rail
from rocket_physics.dynamics.surroundings import AirVelocity, Gravity, Surroundings
from rocket_physics.dynamics.translational import (
    Air,
    DragFn,
    ExtraForce,
    ForceSources,
    ModelOutput,
)
from rocket_physics.errors import ConfigError
from rocket_physics.metrics import flight as flight_metrics
from rocket_physics.metrics import impact as impact_metrics
from rocket_physics.models.protocols import AtmosphereModel, AtmosphereState
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.numerics.grid import SAME_POINT_S, make_step_grid
from rocket_physics.progress import NullSink, ProgressSink
from rocket_physics.simulations.avionics.loop import Avionics, Consumer
from rocket_physics.simulations.march import FlightModels, MarchResult, StepStart, march
from rocket_physics.simulations.scenario_avionics import avionics_from_scenario
from rocket_physics.simulations.scenario_control import Controller, control_from_scenario
from rocket_physics.simulations.scenario_models import (
    dynamics_from_scenario,
    resolve_scenario_models,
)
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import Landing, Provenance, SimulationResult
from rocket_physics.types.state import State
from rocket_physics.types.trajectory import Event, EventLog, Trajectory


class FlightLoop(Protocol):
    """What `run_flight` asks of a loop around the flight: `FlightControl` (a vertical filter and
    a controller) and `Avionics` (sensors, an EKF and your consumer) both are one."""

    def times(self, t_end: float) -> list[float]: ...

    def before_step(self, start: StepStart) -> None: ...

    def force(
        self, t: float, step: int, pos: np.ndarray, vel: np.ndarray, mass: np.ndarray, air: Air
    ) -> np.ndarray: ...

    def histories(self, t: np.ndarray) -> dict[str, np.ndarray]: ...


def run_flight_from_scenario(
    scenario: Scenario,
    registry: ModelRegistry,
    progress: ProgressSink | None = None,
    *,
    n_members: int = 1,
    flight_duration_s: float | None = None,
    controller: Controller | None = None,
    actuator: Actuator | None = None,
    consumer: Consumer | None = None,
) -> SimulationResult:
    """Run a validated `Scenario`: at rest on the pad at ignition, on the site's rail. The flight
    lasts `integration.duration` (120 s unless the scenario says), or `flight_duration_s`.

    `[control]` and `[airbrake]` of the scenario close a loop around the flight
    (`scenario_control.py`). `controller` (any `estimate -> command` callable) and `actuator`
    (any `Actuator` with a force and no moment) replace the ones its law would build.

    `[avionics]` instead runs sensors and an EKF in the flight (`scenario_avionics.py`): the
    result then has a `sensor_log` and the estimate in `trajectory.aux`. `consumer`
    (`NavEstimate -> command | None`) is your controller; `actuator` takes its commands."""
    models = resolve_scenario_models(scenario, registry)
    site = scenario.site
    dynamics = dynamics_from_scenario(scenario, models)
    liftoff_mass = scenario.rocket.dry_mass + scenario.motor.propellant_mass
    rail = rail_direction_ned(site.rail_elevation, site.rail_azimuth)
    frame = LaunchFrame(earth="flat", latitude=site.latitude, elevation=site.elevation)
    duration = scenario.integration.duration if flight_duration_s is None else flight_duration_s
    control: FlightLoop | None
    if scenario.avionics is not None or consumer is not None:
        if controller is not None:
            raise ConfigError(
                "`controller` is for [control]; an [avionics] flight takes `consumer`"
            )
        control, dynamics = avionics_from_scenario(
            scenario, models, dynamics, frame, consumer, actuator
        )
    else:
        control = control_from_scenario(scenario, models, registry, frame, controller, actuator)
    y0 = _pad_state(dynamics, np.tile(rail, (n_members, 1)), liftoff_mass)
    t_grid = make_step_grid(
        0.0,
        duration,
        max_step=scenario.integration.max_step,
        control_sample_rate_hz=scenario.integration.control_sample_rate_hz,
        extra_points=(scenario.motor.burn_time, *(control.times(duration) if control else ())),
    )
    result = run_flight(
        frame,
        y0,
        t_grid,
        rail_direction=np.tile(rail, (n_members, 1)),
        rail_length=site.rail_length,
        gravity=models.gravity,
        thrust=models.thrust,
        drag=models.drag,
        mass_flow_rate=models.mass_flow_rate,
        air_velocity=models.air_velocity,
        atmosphere=models.atmosphere,
        thrust_at_altitude=models.thrust_at_altitude,
        drag_in_air=models.body.drag_in_air,
        parachutes=scenario.recovery.parachutes if scenario.recovery else (),
        burnout_time=scenario.motor.burn_time,
        rail_friction=site.rail_friction,
        model_selection=models.selection,
        seed=scenario.seed,
        schema_version=scenario.schema_version,
        progress=progress,
        control=control,
        dynamics=dynamics,
    )
    # The echo lets a result be read (and its aero history computed) without the scenario at hand.
    return replace(result, config_echo=scenario.model_dump(mode="json"))


def _pad_state(dynamics: Dynamics, rail_direction: np.ndarray, mass: float) -> np.ndarray:
    """Every member at rest on the pad with `mass`. A rigid body lies along the rail."""
    n_members = rail_direction.shape[0]
    if "quat" in dynamics.layout.slices:
        on_rail = np.zeros((n_members, 3))
        on_rail[:, 2] = mass
        return dynamics.on_rail_state(on_rail, rail_direction)
    y0 = np.zeros((n_members, dynamics.layout.n_state))
    y0[:, dynamics.layout.slices["mass"]] = mass
    return y0


def run_flight(
    frame: LaunchFrame,
    y0: np.ndarray,
    t_grid: np.ndarray,
    *,
    rail_direction: np.ndarray,
    rail_length: float | None,
    gravity: Gravity,
    thrust: Callable[[float], ModelOutput],
    drag: DragFn,
    mass_flow_rate: Callable[[float], ModelOutput],
    extra_forces: tuple[ExtraForce, ...] = (),
    air_velocity: AirVelocity | None = None,
    atmosphere: AtmosphereModel | None = None,
    thrust_at_altitude: Callable[[float, np.ndarray], ModelOutput] | None = None,
    drag_in_air: Callable[[AtmosphereState, np.ndarray], ModelOutput] | None = None,
    parachutes: Sequence[Parachute] = (),
    burnout_time: float | None = None,
    rail_friction: float = 0.0,
    model_selection: Mapping[str, str] | None = None,
    seed: int = 0,
    schema_version: int = CURRENT_SCHEMA_VERSION,
    integrator_name: str = "FixedStepRK4",
    progress: ProgressSink | None = None,
    control: FlightLoop | None = None,
    dynamics: Dynamics | None = None,
    stop_at: Literal["apogee"] | None = None,
) -> SimulationResult:
    """Integrate `y0` (`(N, n_state)` of the `dynamics` layout, the point mass by default: pos,
    vel, mass in the launch-site axes, `n_state = 7`) over `t_grid`, until
    `t_grid` ends or every member has landed. `t_grid` may start at any time `t0` (a start in
    mid-flight: thrust and mass flow are functions of the time), and `stop_at="apogee"` ends the
    run at the end of the step in which every member passes its apogee (a member that is already
    descending at the start is refused). `rail_direction` is `(N, 3)`. `rail_length=None`
    means no rail: the flight is free from the start. `rail_exit_speed` is in the metrics when
    some member left the rail (a rocket that stays on it has no exit speed). `parachutes` and
    actuators need the `atmosphere`.
    `burnout_time` (s) only puts the burnout event in the log. With a `control` loop
    (`control_loop.py`) the flight is one member and `t_grid` must hold every time of the loop:
    build it with `make_step_grid(..., extra_points=control.times(t_end))`."""
    dynamics = PointMass() if dynamics is None else dynamics
    if y0.shape[1] != dynamics.layout.n_state:
        raise ConfigError(
            f"run_flight: y0 has {y0.shape[1]} columns but the {dynamics.layout.kind!r} layout "
            f"has {dynamics.layout.n_state}"
        )
    if rail_length is not None and not (math.isfinite(rail_length) and rail_length > 0.0):
        raise ConfigError(f"run_flight: rail_length must be finite and > 0, got {rail_length!r}")
    if parachutes and atmosphere is None:
        raise ConfigError("run_flight: parachutes need an `atmosphere` (the air they push on)")
    if stop_at not in (None, "apogee"):
        raise ConfigError(f"run_flight: stop_at must be None or 'apogee', got {stop_at!r}")
    if stop_at == "apogee":
        descending = y0[:, dynamics.layout.slices["vel"].start + 2] >= 0.0
        if rail_length is not None:
            descending &= ~starts_on_rail(y0, rail_direction)
        if descending.any():
            raise ConfigError(
                "run_flight: stop_at='apogee' but a member is not climbing at the start "
                "(its apogee is already behind it)"
            )
    if control is not None:
        _check_control_fits(control, y0, t_grid)
        extra_forces = (*extra_forces, control.force)
    surroundings = Surroundings(frame, gravity, air_velocity)
    sources = dynamics.world(
        ForceSources(
            surroundings, thrust, drag, extra_forces, atmosphere, thrust_at_altitude, drag_in_air
        )
    )

    flown = march(
        y0,
        t_grid,
        FlightModels(sources, mass_flow_rate, rail_friction, dynamics),
        rail_direction,
        rail_length,
        tuple(parachutes),
        () if burnout_time is None else (burnout_time,),
        None if control is None else control.before_step,
        stop_at == "apogee",
    )
    body_aux = dynamics.aux(sources, flown.t, flown.y, flown.chute_cd_area > 0.0)
    _warn_about_the_body(body_aux, flown.on_rail)
    trajectory = Trajectory(
        t=np.asarray(flown.t, dtype=float),
        y=flown.y,
        layout=dynamics.layout,
        frame=frame,
        aux={
            **_axis_angles(
                surroundings, flown.t, flown.y, rail_direction, flown.on_rail, dynamics.layout
            ),
            "chute_cd_area": flown.chute_cd_area,
            **body_aux,
            **({} if control is None else control.histories(flown.t)),
        },
    )
    (progress or NullSink()).on_step(1.0, "flight complete")

    apogee_agl = impact_metrics.apogee_above_ground(trajectory)
    metrics = {
        "apogee": float(np.max(flight_metrics.apogee(trajectory))),
        "apogee_time": float(np.max(flight_metrics.apogee_time(trajectory))),
        "apogee_agl": float(np.max(apogee_agl)),
    }
    if not np.all(np.isnan(flown.exit_speed)):
        metrics["rail_exit_speed"] = float(np.nanmax(flown.exit_speed))

    return SimulationResult(
        trajectory=trajectory,
        events=EventLog(
            tuple(
                sorted(
                    flown.events + _burnout_events(flown, burnout_time),
                    key=lambda e: (e.time, e.index),
                )
            )
        ),
        metrics=metrics,
        config_echo={},
        provenance=Provenance(
            package_version=rocket_physics.__version__,
            git_describe="unknown",
            schema_version=schema_version,
            seed=seed,
            model_selection=dict(model_selection) if model_selection else {},
            integrator_name=integrator_name,
            step_size=float(t_grid[1] - t_grid[0]) if t_grid.shape[0] > 1 else 0.0,
        ),
        apogee_agl=tuple(float(h) for h in apogee_agl),
        landings=_landings(frame, trajectory, flown),
        sensor_log=control.sensor_log() if isinstance(control, Avionics) else None,
    )


#: Below this dynamic pressure (Pa; about 1.3 m/s at sea level) the flow direction means nothing.
#: Dynamic pressure, not Mach: a scenario without a speed of sound has Mach 0 all along.
_MIN_DYNAMIC_PRESSURE_FOR_ALPHA_WARNING = 1.0


def _warn_about_the_body(body_aux: Mapping[str, np.ndarray], on_rail: np.ndarray) -> None:
    """Two things a user may study but should know about, so they are warnings, not errors: a CP
    forward of the CG as the rocket leaves the rail (it tumbles), and flow from behind (`alpha_t`
    over 90 degrees), where the small-angle aerodynamic model is outside its range."""
    if "static_margin" not in body_aux:
        return
    left = ~on_rail
    first = np.argmax(left, axis=1)  # the first sample off the rail, per member
    margin = body_aux["static_margin"][np.arange(on_rail.shape[0]), first]
    unstable = left.any(axis=1) & (margin < 0.0)
    if unstable.any():
        warnings.warn(
            f"the rocket is statically unstable at rail exit (static margin "
            f"{float(np.min(margin[unstable])):.2f} calibers): the CP is forward of the CG",
            stacklevel=3,
        )
    # Only free flight with a real airspeed counts: at rest on the rail a horizontal wind gives
    # alpha_total = 90 degrees (plus a rounding step) with nothing flying yet.
    moving = left & (body_aux["dynamic_pressure"] > _MIN_DYNAMIC_PRESSURE_FOR_ALPHA_WARNING)
    alpha = np.where(moving, body_aux["alpha_total"], 0.0)
    if np.nanmax(alpha, initial=0.0) > 0.5 * math.pi:
        warnings.warn(
            "the rocket flew tail-first (angle of attack over 90 degrees), where the "
            "normal-force and axial-force model (OpenRocket's, or your table) is least "
            "validated; read the flight after that with care (a parachute releases the "
            "attitude at its opening)",
            stacklevel=3,
        )


def _check_control_fits(control: FlightLoop, y0: np.ndarray, t_grid: np.ndarray) -> None:
    if y0.shape[0] != 1:
        raise ConfigError("a flight with a control loop is one member")
    times = np.asarray(control.times(float(t_grid[-1])))
    above = np.clip(np.searchsorted(t_grid, times), 1, t_grid.size - 1)
    gap = np.minimum(np.abs(t_grid[above] - times), np.abs(t_grid[above - 1] - times))
    if np.any(gap > SAME_POINT_S):
        raise ConfigError(
            "t_grid lacks times of the control loop: build it with "
            "make_step_grid(..., extra_points=control.times(t_end))"
        )


def _landings(
    frame: LaunchFrame, trajectory: Trajectory, flown: MarchResult
) -> tuple[Landing | None, ...]:
    """The touch-down of each landed member: the time of its `ground_impact` event, where it
    rests, and the speed it had when it hit (not the zero speed it has after)."""
    time = np.full(flown.landed.shape, np.nan)
    for event in flown.events:
        if event.kind == "ground_impact":
            time[event.index] = event.time
    position = trajectory.position_site[:, -1, :]  # a landed member rests at its landing point
    start = trajectory.position_site[:, 0, :]
    velocity = frame.velocity_site(time, position, flown.touchdown_velocity)
    return impact_metrics.landings(
        impact_metrics.Impact(
            time=time,
            north=position[:, 0],
            east=position[:, 1],
            ground_range=np.hypot(position[:, 0] - start[:, 0], position[:, 1] - start[:, 1]),
            speed=np.linalg.norm(velocity, axis=-1),
        )
    )


def _burnout_events(flown: MarchResult, burnout_time: float | None) -> tuple[Event, ...]:
    """Burnout of every member that was still flying (or on the rail) at that time: not one that
    had landed before it, nor one past the end of the run."""
    if burnout_time is None or burnout_time > flown.t[-1]:
        return ()
    landed_before = {
        e.index for e in flown.events if e.kind == "ground_impact" and e.time < burnout_time
    }
    return tuple(
        Event(time=burnout_time, index=i, kind="burnout")
        for i in range(flown.y.shape[0])
        if i not in landed_before
    )


def _axis_angles(
    surroundings: Surroundings,
    t: np.ndarray,
    y: np.ndarray,
    rail_direction: np.ndarray,
    on_rail: np.ndarray,
    layout: State,
) -> dict[str, np.ndarray]:
    """Elevation and azimuth of the rocket axis at every sample, `(N, K)`: for a rigid body the
    `x_b` of its attitude; for the point mass the rail direction on the rail, the unit relative
    velocity after (its axis)."""
    if "quat" in layout.slices:
        axis = rotation_matrix(y[..., layout.slices["quat"]])[..., :, 0]
    else:
        e = rail_direction[:, np.newaxis, :]
        pos, vel = y[..., layout.slices["pos"]], y[..., layout.slices["vel"]]
        v_rel = vel - surroundings.at(np.broadcast_to(t, pos.shape[:-1]), pos).v_air
        axis = np.where(
            on_rail[..., np.newaxis], e, point_mass_axis(direction(v_rel, norm(v_rel)), e)
        )
    return {
        "axis_elevation": np.arcsin(np.clip(-axis[..., 2], -1.0, 1.0)),
        "axis_azimuth": np.arctan2(axis[..., 1], axis[..., 0]),
    }
