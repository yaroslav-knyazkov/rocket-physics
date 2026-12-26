"""`Provenance`, `SimulationResult`, `OptimizationResult` (§5.2).

"Every `SimulationResult` carries provenance: package version, `git describe`, `schema_version`,
seed, model selection, integrator name and step size. A number without provenance is not a
result." (§10)
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from rocket_physics.types.trajectory import EventLog, Trajectory


@dataclass(frozen=True)
class Provenance:
    """Everything needed to say a number is reproducible (§10). Plain data: this type does not
    reach for `rocket_physics.__version__` or `git describe` itself — the caller assembling a
    result (L3) supplies them, keeping this L0 type free of any notion of "how to find out"."""

    package_version: str
    git_describe: str
    schema_version: int
    seed: int
    model_selection: Mapping[str, str]
    integrator_name: str
    step_size: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "package_version": self.package_version,
            "git_describe": self.git_describe,
            "schema_version": self.schema_version,
            "seed": self.seed,
            "model_selection": dict(self.model_selection),
            "integrator_name": self.integrator_name,
            "step_size": self.step_size,
        }


@dataclass(frozen=True)
class Landing:
    """Where and when a member came back to the ground. `north` and `east` are in the launch-site
    axes, `ground_range` is the distance from the pad, `speed` the ground speed."""

    time: float
    north: float
    east: float
    ground_range: float
    speed: float

    def to_dict(self) -> dict[str, float]:
        return {
            "time": self.time,
            "north": self.north,
            "east": self.east,
            "ground_range": self.ground_range,
            "speed": self.speed,
        }


@dataclass(frozen=True)
class SensorSeries:
    """One sensor's samples: `time` `(n,)` is when the reading is valid, `truth` and `measured`
    are `(n, d)` with the column names in `columns` (SI units, body axes for the IMU and the
    magnetometer, NED for the GPS)."""

    time: np.ndarray
    truth: np.ndarray
    measured: np.ndarray
    columns: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "time": self.time.tolist(),
            "truth": self.truth.tolist(),
            "measured": self.measured.tolist(),
            "columns": list(self.columns),
        }


@dataclass(frozen=True)
class SensorLog:
    """What the avionics loop saw in one flight (architecture-dof-ekf §9): the raw readings of
    each sensor at its own times (`series`: `accelerometer`, `gyro`, `barometer`, `gps`,
    `magnetometer`, for offline replay), the filter against the truth at the IMU point at every
    IMU sample (`ekf`: truth and estimate of position, velocity and the attitude quaternion;
    `ekf_sigma` `(n, 15|16)` its 1-sigma, error-state order of `ERROR_STATE_NAMES`), and the
    counts: `rejected` updates by the chi-square gate per sensor, and the GPS fixes `skipped`
    for a reason (`invalid`: the receiver had no fix; `replay_buffer`: older than the filter's
    replay buffer)."""

    series: Mapping[str, SensorSeries]
    ekf: SensorSeries
    ekf_sigma: np.ndarray
    sigma_names: tuple[str, ...]
    rejected: Mapping[str, int]
    skipped: Mapping[str, int]
    liftoff_time: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "series": {name: s.to_dict() for name, s in self.series.items()},
            "ekf": self.ekf.to_dict(),
            "ekf_sigma": self.ekf_sigma.tolist(),
            "sigma_names": list(self.sigma_names),
            "rejected": dict(self.rejected),
            "skipped": dict(self.skipped),
            "liftoff_time": self.liftoff_time,
        }


@dataclass(frozen=True)
class SimulationResult:
    """`trajectory`, `events`, `metrics`, `config_echo`, `provenance` (§5.2).

    `metrics` is a plain `name -> value` mapping rather than a dedicated type: each metric is an
    individually testable pure function `Trajectory -> value` (RP-008's `metrics/flight.py`), not
    a 20 KB bundled struct (v1's `flight_stats.py` mistake).

    `apogee_agl` (height above the pad) and `landings` are per member. A member that did not land
    within the run has `None` in `landings`.

    `config_echo` is a plain JSON-safe mapping, not `config.Scenario`: `types/` (this module) does
    not depend on `config/` (§7's layer diagram has both at L0, siblings, not one importing the
    other)."""

    trajectory: Trajectory
    events: EventLog
    metrics: Mapping[str, float]
    config_echo: Mapping[str, Any]
    provenance: Provenance
    apogee_agl: tuple[float, ...] = ()
    landings: tuple[Landing | None, ...] = ()
    sensor_log: SensorLog | None = None  # only a flight with an `[avionics]` loop has one

    def to_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "trajectory": self.trajectory.to_dict(),
            "events": self.events.to_dict(),
            "metrics": dict(self.metrics),
            "config_echo": dict(self.config_echo),
            "provenance": self.provenance.to_dict(),
            "apogee_agl": list(self.apogee_agl),
            "landings": [None if item is None else item.to_dict() for item in self.landings],
        }
        if self.sensor_log is not None:
            data["sensor_log"] = self.sensor_log.to_dict()
        return data


@dataclass(frozen=True)
class OptimizationResult:
    """`x_opt`, `objective`, `constraints`, `iterations`, `history`,
    `inner: list[SimulationResult] | None` (§5.2). `history` is a tuple of JSON-safe snapshots
    (one per iteration) rather than an opaque solver object, so convergence is inspectable and
    testable, not a black box."""

    x_opt: Sequence[float]
    objective: float
    constraints: Mapping[str, float]
    iterations: int
    history: Sequence[Mapping[str, Any]]
    inner: list[SimulationResult] | None

    def to_dict(self) -> dict[str, Any]:
        return {
            "x_opt": list(self.x_opt),
            "objective": self.objective,
            "constraints": dict(self.constraints),
            "iterations": self.iterations,
            "history": [dict(snapshot) for snapshot in self.history],
            "inner": (
                [result.to_dict() for result in self.inner] if self.inner is not None else None
            ),
        }
