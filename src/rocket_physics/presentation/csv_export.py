"""CSV files of a flight, of a Monte Carlo study and of its samples flown again.

    write_flight_csv(api.run_simulation("flight", config), "flight.csv")
    study = api.run_monte_carlo(config, samples=200)
    write_study_csv(study, "study.csv")
    write_sample_csvs(config, study, "runs", [0, 7])

The columns are whatever the result holds; `quantities.py` names those it knows. Numbers are
written in full precision, a missing one as `nan`."""

from __future__ import annotations

import csv
import math
from collections.abc import Iterable, Iterator, Mapping
from dataclasses import fields
from pathlib import Path
from typing import Any

import numpy as np

import rocket_physics.api as api
from rocket_physics.config.dispersion import DISTRIBUTIONS
from rocket_physics.config.scenario import Scenario
from rocket_physics.errors import ConfigError
from rocket_physics.presentation.flight_info import FlightInfo
from rocket_physics.presentation.quantities import INPUT_UNITS, QUANTITIES, header
from rocket_physics.simulations.monte_carlo import apogee_event_time
from rocket_physics.types.monte_carlo import MonteCarloResult
from rocket_physics.types.results import SimulationResult
from rocket_physics.types.trajectory import Trajectory

# A re-flown value further than this from the study's means another scenario.
_SAME_FLIGHT_RTOL = 1e-6
_SAME_FLIGHT_ATOL = 1e-6


def flight_columns(flight: SimulationResult | FlightInfo) -> dict[str, np.ndarray]:
    """`header -> (K,) values` of a one-member flight: time, the state, the aerodynamic and force
    histories, then the other `aux` entries. A `FlightInfo` lends its cached history.

    `pos` and `vel` are in the launch-site axes (North, East, Down), from the result's
    `LaunchFrame`, not as stored by the integrator (the same numbers on a flat Earth); without a
    frame they are as stored, under `pos_0`, ... A result without a scenario (a raw `run_flight`)
    has no histories, so no Mach number, drag or thrust columns.

    A quantity that appears twice (the mass) is written once; if the two differ, the later one is
    kept as `name_2`."""
    if isinstance(flight, FlightInfo):
        info, result = flight, flight.result
    else:
        info, result = None, flight
    trajectory = result.trajectory
    members = trajectory.y.shape[0]
    if members != 1:
        raise ConfigError(f"a flight table holds one member, this result has {members}")
    if info is None and result.config_echo:
        info = FlightInfo(result)

    columns: dict[str, np.ndarray] = {}
    for name, values, unit, names in _sources(trajectory, info):
        for column, array in _split(name, values, unit, names):
            _add(columns, column, array)
    return columns


def write_flight_csv(flight: SimulationResult | FlightInfo, path: str | Path) -> None:
    """One row per stored time step; the columns are those of `flight_columns`."""
    columns = flight_columns(flight)
    _write(path, columns, zip(*(c.tolist() for c in columns.values()), strict=True))


def sensor_tables(flight: SimulationResult) -> dict[str, dict[str, np.ndarray]]:
    """`table name -> header -> (n,) values` of the sensor log of an avionics flight: one table per
    sensor (its own times, the truth and the reading of each component) and `ekf` (the filter's
    state at the IMU point against the truth, and its 1-sigma, at every IMU sample). The state of
    the filter over the step grid is already in `flight_columns` (`est_*`, `nis_*`)."""
    log = flight.sensor_log
    if log is None:
        raise ConfigError("this flight has no sensor log: add an [avionics] block to the scenario")
    tables: dict[str, dict[str, np.ndarray]] = {}
    for name, series in {**log.series, "ekf": log.ekf}.items():
        table = {"t [s]": series.time}
        for i, column in enumerate(series.columns):
            table[f"{column}_truth"] = series.truth[:, i]
            table[f"{column}_measured" if name != "ekf" else f"{column}_estimate"] = (
                series.measured[:, i]
            )
        tables[name] = table
    for i, name in enumerate(log.sigma_names):
        tables["ekf"][f"sigma_{name}"] = log.ekf_sigma[:, i]
    return tables


def write_sensor_csvs(flight: SimulationResult, directory: str | Path) -> list[Path]:
    """One CSV per table of `sensor_tables`, `sensors_<name>.csv` in `directory` (made if needed).
    No file is overwritten: `ConfigError`, before anything is written, if one exists."""
    tables = sensor_tables(flight)
    folder = Path(directory)
    paths = [folder / f"sensors_{name}.csv" for name in tables]
    existing = [str(p) for p in paths if p.exists()]
    if existing:
        raise ConfigError(f"will not overwrite: {', '.join(existing)}")
    folder.mkdir(parents=True, exist_ok=True)
    for path, table in zip(paths, tables.values(), strict=True):
        _write(path, table, zip(*(c.tolist() for c in table.values()), strict=True))
    return paths


def write_study_csv(study: MonteCarloResult, path: str | Path) -> None:
    """One row per sample: its index, what was drawn, what the flight gave and its status (`ok`,
    `not_landed` or `failed`, with the reason)."""
    reasons = {item.index: item.reason for item in study.failed}
    landing = study.metrics["landing_range"]
    inputs = [_input_header(study, name) for name in study.inputs]
    metrics = [header(name, QUANTITIES.get(name, (None,))[0]) for name in study.metrics]
    arrays = [array.tolist() for array in (*study.inputs.values(), *study.metrics.values())]

    def row(k: int) -> list[Any]:
        status = "failed" if k in reasons else "ok" if math.isfinite(landing[k]) else "not_landed"
        return [k, *(array[k] for array in arrays), status, reasons.get(k, "")]

    names = ["index", *inputs, *metrics, "status", "reason"]
    _write(path, names, map(row, range(study.samples)))


def write_sample_csvs(
    config: Mapping[str, Any] | Scenario,
    study: MonteCarloResult,
    directory: str | Path,
    indices: Iterable[int] | None = None,
) -> list[Path]:
    """Fly the samples `indices` (all by default) of `study` again and write one flight CSV each,
    `sample_<index>.csv`; failed samples are skipped and a repeated index is written once. A study
    keeps no trajectories, so this costs one full flight per file. No file is ever overwritten:
    `ConfigError`, before any flight, if one of them already exists. `config` must be the one the
    study was run from: `ConfigError` for another seed or dispersion, or for a flight whose apogee
    or landing is not the study's. A call that fails removes the files it wrote."""
    scenario = api.validate(config)
    if scenario.seed != study.seed:
        raise ConfigError(f"the config has seed {scenario.seed}, the study seed {study.seed}")
    if scenario.dispersion.fields != study.distributions:
        raise ConfigError("the dispersion of the config is not that of the study")
    chosen = list(range(study.samples) if indices is None else indices)
    outside = [k for k in chosen if not 0 <= k < study.samples]
    if outside:
        raise ConfigError(f"sample index {outside[0]} is not in 0..{study.samples - 1}")

    failed = {item.index for item in study.failed}
    directory = Path(directory)
    width = len(str(study.samples - 1))
    targets = {k: directory / f"sample_{k:0{width}d}.csv" for k in chosen if k not in failed}
    if existing := [path for path in targets.values() if path.exists()]:
        raise ConfigError(f"{existing[0]} already exists; choose another directory or remove it")
    directory.mkdir(parents=True, exist_ok=True)
    paths: list[Path] = []
    try:
        for k, path in targets.items():
            result = api.run_simulation("flight", api.monte_carlo_sample(scenario, k))
            if (difference := _difference(study, k, result)) is not None:
                raise ConfigError(f"sample {k}: {difference}; this is not the config of the study")
            paths.append(path)
            write_flight_csv(result, path)
    except BaseException:
        for path in paths:
            path.unlink(missing_ok=True)
        raise
    return paths


def _difference(study: MonteCarloResult, index: int, result: SimulationResult) -> str | None:
    """The first value of the re-flown sample that is not the study's, described."""
    landing = result.landings[0]
    flown = {
        "apogee_agl": result.apogee_agl[0],
        "apogee_time": apogee_event_time(result),
        "landing_north": math.nan if landing is None else landing.north,
        "landing_east": math.nan if landing is None else landing.east,
        "flight_time": math.nan if landing is None else landing.time,
        "landing_speed": math.nan if landing is None else landing.speed,
    }
    for name, value in flown.items():
        expected = float(study.metrics[name][index])
        same = math.isclose(value, expected, rel_tol=_SAME_FLIGHT_RTOL, abs_tol=_SAME_FLIGHT_ATOL)
        if not (same or math.isnan(value) and math.isnan(expected)):
            return f"{name} is {value}, the study has {expected}"
    return None


def _sources(
    trajectory: Trajectory, info: FlightInfo | None
) -> Iterator[tuple[str, np.ndarray, str | None, tuple[str, ...]]]:
    """`(source name, (K, ...) values, unit, column names)` of everything the flight holds."""

    def known(name: str, values: np.ndarray) -> tuple[str, np.ndarray, str | None, tuple[str, ...]]:
        unit, names = QUANTITIES.get(name, (None, ()))
        return name, values, unit, names

    yield known("t", trajectory.t)
    frame, t, slices = trajectory.frame, trajectory.t, trajectory.layout.slices
    for name, part in slices.items():
        values = trajectory.y[..., part]
        if name in ("pos", "vel"):
            if frame is None:  # the axes are unknown, the unit is not
                yield name, values[0], QUANTITIES[name][0], ()
                continue
            pos = trajectory.y[..., slices["pos"]]
            values = (
                frame.position_site(t, values)
                if name == "pos"
                else frame.velocity_site(t, pos, values)
            )
        yield known(name, values[0])
    if info is not None:
        history = info.history
        for item in fields(history):
            if item.name not in ("t", "body"):
                yield known(item.name, getattr(history, item.name))
        for name, values in history.body.items():  # rigid-body flights only
            yield known(name, np.asarray(values))
    for name, values in trajectory.aux.items():
        yield known(name, np.asarray(values)[0])


def _split(
    name: str, values: np.ndarray, unit: str | None, names: tuple[str, ...]
) -> Iterator[tuple[str, np.ndarray]]:
    """`values` `(K, ...)` as named `(K,)` columns."""
    shape = values.shape[1:]
    flat = values.reshape(len(values), math.prod(shape))
    if len(names) != flat.shape[1]:
        if shape in ((), (1,)):
            names = (name,)
        else:
            names = tuple("_".join([name, *map(str, index)]) for index in np.ndindex(shape))
    for column, array in zip(names, flat.T, strict=True):
        yield header(column, unit), array


def _add(columns: dict[str, np.ndarray], name: str, values: np.ndarray) -> None:
    base, bracket, unit = name.partition(" [")
    number = 1
    while name in columns:
        if np.array_equal(columns[name], values, equal_nan=True):
            return
        number += 1
        name = f"{base}_{number}{bracket}{unit}"
    columns[name] = np.array(values)  # a copy: editing a column must not edit the flight


def _input_header(study: MonteCarloResult, path: str) -> str:
    ((distribution, _),) = study.distributions[path].items()
    if DISTRIBUTIONS[distribution].relative:  # the draw is a factor on the nominal value
        return header(f"{path} factor", "-")
    pattern = ".".join("*" if part.isdigit() else part for part in path.split("."))
    return header(path, INPUT_UNITS.get(pattern))


def _write(path: str | Path, names: Iterable[str], rows: Iterable[Iterable[Any]]) -> None:
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(names)
        writer.writerows(rows)
