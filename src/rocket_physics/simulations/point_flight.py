"""`simulations/point_flight.py` -- L3: one flight of the vector point mass, with the launch rail
(architecture-eci-frames §6.5, §6.6).

Each member starts on the rail if it starts on the pad, and leaves it for good once its travel
reaches `rail_length`. The step in which that happens is split at the release time, found by
bisection, so the output grid does not change. Random forces are drawn by the caller once per
step: every RHS call receives the step index and the four RK4 stages of a step share it.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass

import numpy as np

import rocket_physics
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.schema_version import CURRENT_SCHEMA_VERSION
from rocket_physics.dynamics.axis import point_mass_axis
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.dynamics.rail import (
    from_rail_state,
    make_rail_rhs,
    starts_on_rail,
    to_rail_state,
)
from rocket_physics.dynamics.surroundings import AirVelocity, Gravity, Surroundings
from rocket_physics.dynamics.translational import (
    DragFn,
    ExtraForce,
    ForceSources,
    ModelOutput,
    StepRHS,
    make_point_rhs,
)
from rocket_physics.errors import ConfigError
from rocket_physics.metrics import flight as flight_metrics
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.numerics.rk4 import FixedStepRK4
from rocket_physics.progress import NullSink, ProgressSink
from rocket_physics.simulations.flight import DEFAULT_FLIGHT_DURATION_S, resolve_scenario_models
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import Provenance, SimulationResult
from rocket_physics.types.state import point_cartesian_state
from rocket_physics.types.trajectory import EventLog, Trajectory

#: Bisection tolerance (s) of the release time; the residual position error is this times the
#: speed along the rail (~1e-11 m).
RAIL_RELEASE_TIME_TOL_S = 1e-12


@dataclass(frozen=True)
class _Models:
    """Builds the RHS of either phase for the rail directions of some members."""

    sources: ForceSources
    mass_flow_rate: Callable[[float], ModelOutput]

    def free(self, rail_direction: np.ndarray) -> StepRHS:
        return make_point_rhs(self.sources, self.mass_flow_rate, rail_direction)

    def rail(self, rail_direction: np.ndarray) -> StepRHS:
        return make_rail_rhs(self.sources, self.mass_flow_rate, rail_direction)


def _rk4(rhs: StepRHS, y: np.ndarray, t_lo: float, t_hi: float, step: int) -> np.ndarray:
    """One RK4 step from `t_lo` to `t_hi`; all four stages see the same `step`."""
    grid = np.array([t_lo, t_hi])
    return FixedStepRK4().integrate(lambda t, state: rhs(t, state, step), y, grid).y[:, 1, :]


def _release(
    models: _Models,
    rail_length: float,
    y_lo: np.ndarray,
    rail_direction: np.ndarray,
    t_lo: float,
    t_hi: float,
    step: int,
) -> tuple[np.ndarray, float]:
    """One member whose travel passes `rail_length` within the step: bisect the release time on the
    rail RHS, then fly the rest of the step free. Returns the state at `t_hi` and the exit speed."""
    rail_rhs = models.rail(rail_direction)
    r_lo = to_rail_state(y_lo, rail_direction)

    def travel_after(tau: float) -> np.ndarray:
        return _rk4(rail_rhs, r_lo, t_lo, t_lo + tau, step)

    lo, hi = 0.0, t_hi - t_lo
    while hi - lo > RAIL_RELEASE_TIME_TOL_S:
        mid = 0.5 * (lo + hi)
        if travel_after(mid)[0, 0] >= rail_length:
            hi = mid
        else:
            lo = mid
    r_release = travel_after(hi)
    y_release = from_rail_state(r_release, rail_direction)
    if t_hi - (t_lo + hi) > 0.0:
        y_release = _rk4(models.free(rail_direction), y_release, t_lo + hi, t_hi, step)
    return y_release[0], float(r_release[0, 1])


def _axis(
    surroundings: Surroundings,
    t: np.ndarray,
    y: np.ndarray,
    rail_direction: np.ndarray,
    on_rail: np.ndarray,
) -> np.ndarray:
    """Rocket axis at every sample, `(N, K, 3)`: the rail direction on the rail, `unit(v_rel)`
    after."""
    e = rail_direction[:, np.newaxis, :]
    pos, vel = y[..., 0:3], y[..., 3:6]
    v_rel = vel - surroundings.at(np.broadcast_to(t, pos.shape[:-1]), pos).v_air
    return np.where(on_rail[..., np.newaxis], e, point_mass_axis(v_rel, e))


def run_point_flight_from_scenario(
    scenario: Scenario,
    registry: ModelRegistry,
    progress: ProgressSink | None = None,
    *,
    n_members: int = 1,
    flight_duration_s: float = DEFAULT_FLIGHT_DURATION_S,
) -> SimulationResult:
    """The vector point mass for a validated `Scenario`: at rest on the pad at ignition, on the
    site's rail, flat Earth."""
    models = resolve_scenario_models(scenario, registry)
    site = scenario.site
    y0 = np.zeros((n_members, point_cartesian_state().n_state))
    y0[:, 6] = scenario.rocket.dry_mass + scenario.motor.propellant_mass
    rail = rail_direction_ned(site.rail_elevation, site.rail_azimuth)
    t_grid = make_step_grid(
        0.0,
        flight_duration_s,
        max_step=scenario.integration.max_step,
        control_sample_rate_hz=scenario.integration.control_sample_rate_hz,
    )
    return run_point_flight(
        LaunchFrame(earth="flat", latitude=site.latitude, elevation=site.elevation),
        y0,
        t_grid,
        rail_direction=np.tile(rail, (n_members, 1)),
        rail_length=site.rail_length,
        gravity=models.gravity,
        thrust=models.thrust,
        drag=models.drag,
        mass_flow_rate=models.mass_flow_rate,
        model_selection=models.selection,
        seed=scenario.seed,
        schema_version=scenario.schema_version,
        progress=progress,
    )


def run_point_flight(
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
    model_selection: Mapping[str, str] | None = None,
    seed: int = 0,
    schema_version: int = CURRENT_SCHEMA_VERSION,
    integrator_name: str = "FixedStepRK4",
    progress: ProgressSink | None = None,
) -> SimulationResult:
    """Integrate `y0` (`(N, 7)`: pos, vel, mass in the launch-site axes) over `t_grid`.
    `rail_direction` is `(N, 3)`. `rail_length=None` means no rail: the flight is free from the
    start. `rail_exit_speed` is in the metrics only when a rail is used."""
    if rail_length is not None and not rail_length > 0.0:
        raise ConfigError(f"run_point_flight: rail_length must be > 0, got {rail_length!r}")
    layout = point_cartesian_state()
    surroundings = Surroundings(frame, gravity, air_velocity)
    models = _Models(ForceSources(surroundings, thrust, drag, extra_forces), mass_flow_rate)
    free_rhs = models.free(rail_direction)
    rail_rhs = models.rail(rail_direction)

    n_members, n_steps = y0.shape[0], t_grid.shape[0]
    on_rail = (
        starts_on_rail(y0, rail_direction)
        if rail_length is not None
        else np.zeros(n_members, dtype=bool)
    )
    y = np.empty((n_members, n_steps, layout.n_state))
    y[:, 0, :] = y0
    on_rail_log = np.empty((n_members, n_steps), dtype=bool)
    on_rail_log[:, 0] = on_rail
    exit_speed = np.full(n_members, np.nan)

    for step in range(n_steps - 1):
        t_lo, t_hi = float(t_grid[step]), float(t_grid[step + 1])
        current = y[:, step, :]
        nxt = _rk4(free_rhs, current, t_lo, t_hi, step) if not on_rail.all() else current.copy()
        if on_rail.any():
            assert rail_length is not None
            r = _rk4(rail_rhs, to_rail_state(current, rail_direction), t_lo, t_hi, step)
            back_on_pad = on_rail & (r[:, 0] < 0.0)  # slid back after a thrust shortfall
            r[back_on_pad, 0:2] = 0.0
            nxt[on_rail] = from_rail_state(r, rail_direction)[on_rail]
            for member in np.flatnonzero(on_rail & (r[:, 0] >= rail_length)):
                one = slice(member, member + 1)
                nxt[member], exit_speed[member] = _release(
                    models, rail_length, current[one], rail_direction[one], t_lo, t_hi, step
                )
                on_rail[member] = False
        y[:, step + 1, :] = nxt
        on_rail_log[:, step + 1] = on_rail

    axis = _axis(surroundings, t_grid, y, rail_direction, on_rail_log)
    trajectory = Trajectory(
        t=np.asarray(t_grid, dtype=float),
        y=y,
        layout=layout,
        frame=frame,
        aux={
            "axis_elevation": np.arcsin(np.clip(-axis[..., 2], -1.0, 1.0)),
            "axis_azimuth": np.arctan2(axis[..., 1], axis[..., 0]),
        },
    )
    (progress or NullSink()).on_step(1.0, "flight complete")

    metrics: dict[str, float] = {
        "apogee": float(np.max(flight_metrics.apogee(trajectory))),
        "apogee_time": float(np.max(flight_metrics.apogee_time(trajectory))),
    }
    if rail_length is not None:
        last_speed = trajectory.speed[:, -1]  # a member that never left reports its last speed
        metrics["rail_exit_speed"] = float(
            np.max(np.where(np.isnan(exit_speed), last_speed, exit_speed))
        )

    return SimulationResult(
        trajectory=trajectory,
        events=EventLog(),
        metrics=metrics,
        config_echo={},
        provenance=Provenance(
            package_version=rocket_physics.__version__,
            git_describe="unknown",
            schema_version=schema_version,
            seed=seed,
            model_selection=dict(model_selection) if model_selection else {},
            integrator_name=integrator_name,
            step_size=float(t_grid[1] - t_grid[0]) if n_steps > 1 else 0.0,
        ),
    )
