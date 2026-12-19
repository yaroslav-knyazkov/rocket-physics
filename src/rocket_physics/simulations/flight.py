"""`simulations/flight.py` -- L3: one flight of the point mass, with the launch rail and, if the
scenario has them, parachutes (architecture-eci-frames §6.5, §6.6; parachute.tex).

`simulations/march.py` runs the steps. A member stops at the ground: it is located by bisection,
rests at the landing point, and the run ends once every member has landed, so the trajectory may
be shorter than `t_grid`.

`run_flight` is pure: model callables and an initial state in, a `SimulationResult` out.
`run_flight_from_scenario` is the thin wrapper `simulations/registry.py` registers as `"flight"`;
a flight starts at ignition, at rest on the pad, on the site's rail.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import replace

import numpy as np

import rocket_physics
from rocket_physics.config.recovery import Parachute
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.schema_version import CURRENT_SCHEMA_VERSION
from rocket_physics.dynamics.axis import direction, norm, point_mass_axis
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.surroundings import AirVelocity, Gravity, Surroundings
from rocket_physics.dynamics.translational import DragFn, ExtraForce, ForceSources, ModelOutput
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.metrics import flight as flight_metrics
from rocket_physics.metrics import impact as impact_metrics
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.progress import NullSink, ProgressSink
from rocket_physics.simulations.march import FlightModels, MarchResult, march
from rocket_physics.simulations.scenario_models import resolve_scenario_models
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import Landing, Provenance, SimulationResult
from rocket_physics.types.state import point_state
from rocket_physics.types.trajectory import Event, EventLog, Trajectory

#: A fixed, generous flight duration for `run_flight_from_scenario`; the run stops earlier when
#: every member has landed.
DEFAULT_FLIGHT_DURATION_S = 120.0


def run_flight_from_scenario(
    scenario: Scenario,
    registry: ModelRegistry,
    progress: ProgressSink | None = None,
    *,
    n_members: int = 1,
    flight_duration_s: float = DEFAULT_FLIGHT_DURATION_S,
) -> SimulationResult:
    """Run a validated `Scenario`: at rest on the pad at ignition, on the site's rail."""
    if scenario.dynamics != "point":
        raise ModelError(
            f"dynamics={scenario.dynamics!r} is not implemented yet "
            "(planar is M2, 6dof is M3); only 'point' runs"
        )
    models = resolve_scenario_models(scenario, registry)
    site = scenario.site
    y0 = np.zeros((n_members, point_state().n_state))
    y0[:, 6] = scenario.rocket.dry_mass + scenario.motor.propellant_mass
    rail = rail_direction_ned(site.rail_elevation, site.rail_azimuth)
    t_grid = make_step_grid(
        0.0,
        flight_duration_s,
        max_step=scenario.integration.max_step,
        control_sample_rate_hz=scenario.integration.control_sample_rate_hz,
    )
    result = run_flight(
        LaunchFrame(earth="flat", latitude=site.latitude, elevation=site.elevation),
        y0,
        t_grid,
        rail_direction=np.tile(rail, (n_members, 1)),
        rail_length=site.rail_length,
        gravity=models.gravity,
        thrust=models.thrust,
        drag=models.drag,
        mass_flow_rate=models.mass_flow_rate,
        air_velocity=models.air_velocity,
        air_density=models.air_density,
        parachutes=scenario.recovery.parachutes if scenario.recovery else (),
        burnout_time=scenario.motor.burn_time,
        model_selection=models.selection,
        seed=scenario.seed,
        schema_version=scenario.schema_version,
        progress=progress,
    )
    # The echo lets a result be read (and its aero history computed) without the scenario at hand.
    return replace(result, config_echo=scenario.model_dump(mode="json"))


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
    air_density: Callable[[np.ndarray], np.ndarray] | None = None,
    parachutes: Sequence[Parachute] = (),
    burnout_time: float | None = None,
    model_selection: Mapping[str, str] | None = None,
    seed: int = 0,
    schema_version: int = CURRENT_SCHEMA_VERSION,
    integrator_name: str = "FixedStepRK4",
    progress: ProgressSink | None = None,
) -> SimulationResult:
    """Integrate `y0` (`(N, 7)`: pos, vel, mass in the launch-site axes) over `t_grid`, until
    `t_grid` ends or every member has landed. `rail_direction` is `(N, 3)`. `rail_length=None`
    means no rail: the flight is free from the start. `rail_exit_speed` is in the metrics when
    some member started on the rail. `parachutes` need `air_density(altitude)`. `burnout_time`
    (s) only puts the burnout event in the log."""
    if rail_length is not None and not (math.isfinite(rail_length) and rail_length > 0.0):
        raise ConfigError(f"run_flight: rail_length must be finite and > 0, got {rail_length!r}")
    if parachutes and air_density is None:
        raise ConfigError("run_flight: parachutes need `air_density` (the air they push on)")
    surroundings = Surroundings(frame, gravity, air_velocity)
    sources = ForceSources(surroundings, thrust, drag, extra_forces, air_density)

    flown = march(
        y0,
        t_grid,
        FlightModels(sources, mass_flow_rate),
        rail_direction,
        rail_length,
        tuple(parachutes),
    )
    trajectory = Trajectory(
        t=np.asarray(flown.t, dtype=float),
        y=flown.y,
        layout=point_state(),
        frame=frame,
        aux={
            **_axis_angles(surroundings, flown.t, flown.y, rail_direction, flown.on_rail),
            "chute_cd_area": flown.chute_cd_area,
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
) -> dict[str, np.ndarray]:
    """Elevation and azimuth of the rocket axis at every sample, `(N, K)`: the rail direction on
    the rail, the unit relative velocity after."""
    e = rail_direction[:, np.newaxis, :]
    pos, vel = y[..., 0:3], y[..., 3:6]
    v_rel = vel - surroundings.at(np.broadcast_to(t, pos.shape[:-1]), pos).v_air
    axis = np.where(on_rail[..., np.newaxis], e, point_mass_axis(direction(v_rel, norm(v_rel)), e))
    return {
        "axis_elevation": np.arcsin(np.clip(-axis[..., 2], -1.0, 1.0)),
        "axis_azimuth": np.arctan2(axis[..., 1], axis[..., 0]),
    }
