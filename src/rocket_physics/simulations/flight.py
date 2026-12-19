"""`simulations/flight.py` -- L3: one flight of the point mass, with the launch rail
(architecture-eci-frames §6.5, §6.6).

Each member starts on the rail if it starts on the pad, and leaves it for good once its travel
reaches `rail_length`. The step in which that happens is split at the release time, found by
bisection, so the output grid does not change. Random forces are drawn by the caller once per
step: every RHS call receives the step index and the four RK4 stages of a step share it.

`run_flight` is pure: model callables and an initial state in, a `SimulationResult` out.
`run_flight_from_scenario` is the thin wrapper `simulations/registry.py` registers as `"flight"`;
a flight starts at ignition, at rest on the pad, on the site's rail.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass

import numpy as np

import rocket_physics
from rocket_physics.config.scenario import Scenario
from rocket_physics.config.schema_version import CURRENT_SCHEMA_VERSION
from rocket_physics.dynamics.axis import direction, norm, point_mass_axis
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
from rocket_physics.errors import ConfigError, ModelError
from rocket_physics.metrics import flight as flight_metrics
from rocket_physics.metrics import impact as impact_metrics
from rocket_physics.models.registry import ModelRegistry
from rocket_physics.numerics.grid import make_step_grid
from rocket_physics.numerics.rk4 import FixedStepRK4
from rocket_physics.progress import NullSink, ProgressSink
from rocket_physics.simulations.scenario_models import resolve_scenario_models
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import Provenance, SimulationResult
from rocket_physics.types.state import point_state
from rocket_physics.types.trajectory import EventLog, Trajectory

#: A fixed, generous flight duration for `run_flight_from_scenario`; the run does not stop at
#: impact.
DEFAULT_FLIGHT_DURATION_S = 120.0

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
    return run_flight(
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
        model_selection=models.selection,
        seed=scenario.seed,
        schema_version=scenario.schema_version,
        progress=progress,
    )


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
    model_selection: Mapping[str, str] | None = None,
    seed: int = 0,
    schema_version: int = CURRENT_SCHEMA_VERSION,
    integrator_name: str = "FixedStepRK4",
    progress: ProgressSink | None = None,
) -> SimulationResult:
    """Integrate `y0` (`(N, 7)`: pos, vel, mass in the launch-site axes) over `t_grid`.
    `rail_direction` is `(N, 3)`. `rail_length=None` means no rail: the flight is free from the
    start. `rail_exit_speed` is in the metrics when some member started on the rail."""
    if rail_length is not None and not (math.isfinite(rail_length) and rail_length > 0.0):
        raise ConfigError(f"run_flight: rail_length must be finite and > 0, got {rail_length!r}")
    surroundings = Surroundings(frame, gravity, air_velocity)
    models = _Models(ForceSources(surroundings, thrust, drag, extra_forces), mass_flow_rate)

    y, on_rail, exit_speed = _march(y0, t_grid, models, rail_direction, rail_length)
    trajectory = Trajectory(
        t=np.asarray(t_grid, dtype=float),
        y=y,
        layout=point_state(),
        frame=frame,
        aux=_axis_angles(surroundings, t_grid, y, rail_direction, on_rail),
    )
    (progress or NullSink()).on_step(1.0, "flight complete")

    apogee_agl = impact_metrics.apogee_above_ground(trajectory)
    metrics = {
        "apogee": float(np.max(flight_metrics.apogee(trajectory))),
        "apogee_time": float(np.max(flight_metrics.apogee_time(trajectory))),
        "apogee_agl": float(np.max(apogee_agl)),
    }
    if not np.all(np.isnan(exit_speed)):
        metrics["rail_exit_speed"] = float(np.nanmax(exit_speed))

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
            step_size=float(t_grid[1] - t_grid[0]) if t_grid.shape[0] > 1 else 0.0,
        ),
        apogee_agl=tuple(float(h) for h in apogee_agl),
        landings=impact_metrics.landings(impact_metrics.impact(trajectory)),
    )


def _march(
    y0: np.ndarray,
    t_grid: np.ndarray,
    models: _Models,
    rail_direction: np.ndarray,
    rail_length: float | None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The step loop. Returns the states `(N, K, 7)`, whether each member is on the rail at
    each sample `(N, K)`, and each member's rail exit speed `(N,)`: NaN for a member that never
    was on the rail, its last speed if it never left."""
    free_rhs, rail_rhs = models.free(rail_direction), models.rail(rail_direction)
    n_members, n_samples = y0.shape[0], t_grid.shape[0]
    on_rail = (
        starts_on_rail(y0, rail_direction)
        if rail_length is not None
        else np.zeros(n_members, dtype=bool)
    )
    y = np.empty((n_members, n_samples, y0.shape[1]))
    y[:, 0, :] = y0
    on_rail_log = np.empty((n_members, n_samples), dtype=bool)
    on_rail_log[:, 0] = on_rail
    exit_speed = np.full(n_members, np.nan)

    for step in range(n_samples - 1):
        t_lo, t_hi = float(t_grid[step]), float(t_grid[step + 1])
        current = y[:, step, :]
        nxt = _rk4(free_rhs, current, t_lo, t_hi, step) if not on_rail.all() else current.copy()
        if on_rail.any():
            assert rail_length is not None
            r = _rk4(rail_rhs, to_rail_state(current, rail_direction), t_lo, t_hi, step)
            r[on_rail & (r[:, 0] < 0.0), 0:2] = 0.0  # slid back after a thrust shortfall
            nxt[on_rail] = from_rail_state(r, rail_direction)[on_rail]
            for member in np.flatnonzero(on_rail & (r[:, 0] >= rail_length)):
                one = slice(member, member + 1)
                nxt[member], exit_speed[member] = _release(
                    models, rail_length, current[one], rail_direction[one], t_lo, t_hi, step
                )
                on_rail[member] = False
        y[:, step + 1, :] = nxt
        on_rail_log[:, step + 1] = on_rail

    exit_speed[on_rail] = np.linalg.norm(y[on_rail, -1, 3:6], axis=-1)  # never left the rail
    return y, on_rail_log, exit_speed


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

    def rail_state_after(tau: float) -> np.ndarray:
        return _rk4(rail_rhs, r_lo, t_lo, t_lo + tau, step)

    lo, hi = 0.0, t_hi - t_lo
    while hi - lo > RAIL_RELEASE_TIME_TOL_S:
        mid = 0.5 * (lo + hi)
        if rail_state_after(mid)[0, 0] >= rail_length:
            hi = mid
        else:
            lo = mid
    r_release = rail_state_after(hi)
    y_release = from_rail_state(r_release, rail_direction)
    if t_hi - (t_lo + hi) > 0.0:
        y_release = _rk4(models.free(rail_direction), y_release, t_lo + hi, t_hi, step)
    return y_release[0], float(r_release[0, 1])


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
