"""CSV export of a flight, of a Monte Carlo study and of its re-flown samples."""

from __future__ import annotations

import copy
import csv
import subprocess
import sys
import tomllib
from dataclasses import fields, replace
from pathlib import Path

import numpy as np
import pytest

import rocket_physics.api as api
from rocket_physics.errors import ConfigError
from rocket_physics.presentation import (
    FlightInfo,
    flight_columns,
    write_flight_csv,
    write_sample_csvs,
    write_study_csv,
)
from rocket_physics.presentation.monte_carlo_info import MonteCarloInfo
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import Provenance, SimulationResult
from rocket_physics.types.state import State
from rocket_physics.types.trajectory import EventLog, Trajectory

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"
CONTROLLED = Path(__file__).resolve().parents[2] / "examples" / "demo_rocket.toml"


def _config() -> dict:
    config = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    config["integration"]["max_step"] = 0.05
    config["environment"]["atmosphere"] = {"name": "isa", "params": {}}
    config["recovery"] = {"parachutes": [{"drag_coefficient": 1.5, "area": 0.5, "delay": 1.0}]}
    config["dispersion"] = {
        "fields": {
            "rocket.dry_mass": {"normal": [5.0, 5.0]},
            "motor.thrust_curve.F": {"scale_normal": [0.03]},
        }
    }
    return config


def _read(path: Path) -> tuple[list[str], dict[str, list[str]]]:
    with path.open(newline="", encoding="utf-8") as stream:
        header, *rows = list(csv.reader(stream))
    assert len(set(header)) == len(header), "a column name is used twice"
    return header, {name: [row[i] for row in rows] for i, name in enumerate(header)}


def _numbers(column: list[str]) -> np.ndarray:
    return np.array([float(text) for text in column])


def _same(column: list[str], array: np.ndarray) -> None:
    np.testing.assert_array_equal(_numbers(column), array)  # NaN equals NaN here


@pytest.fixture(scope="module")
def result() -> SimulationResult:
    return api.run_simulation("flight", _config())


def test_a_flight_csv_reads_back_as_the_arrays_it_came_from(
    result: SimulationResult, tmp_path: Path
) -> None:
    path = tmp_path / "flight.csv"
    write_flight_csv(result, path)
    header, columns = _read(path)
    trajectory, history = result.trajectory, FlightInfo(result).history

    assert header[0] == "t [s]"
    _same(columns["t [s]"], trajectory.t)
    for i, axis in enumerate("NED"):
        _same(columns[f"x_{axis} [m]"], trajectory.position_site[0, :, i])
        _same(columns[f"v_{axis} [m/s]"], trajectory.velocity_site[0, :, i])
    _same(columns["mass [kg]"], trajectory.y[0, :, 6])
    for name, values in {
        "altitude_agl [m]": history.height,
        "altitude_msl [m]": history.altitude,
        "speed [m/s]": history.speed,
        "mach [-]": history.mach,
        "dynamic_pressure [Pa]": history.dynamic_pressure,
        "body_drag [N]": history.drag,
        "chute_drag [N]": history.chute_drag,
        "actuator_force [N]": history.actuator_force,
        "thrust [N]": history.thrust,
        "chute_cd_area [m^2]": trajectory.aux["chute_cd_area"][0],
        "axis_elevation [rad]": trajectory.aux["axis_elevation"][0],
    }.items():
        _same(columns[name], values)
    # one column for each field of the state, of aux and of the history; mass only once
    n_history = len(fields(history)) - 3 + len(history.body)  # without t, mass, the body dict
    assert len(header) == 1 + trajectory.layout.n_state + n_history + len(trajectory.aux)
    "".join(header).encode("ascii")


def test_a_flight_info_is_accepted_and_its_history_is_reused(
    result: SimulationResult, tmp_path: Path
) -> None:
    info = FlightInfo(result)
    info.__dict__["history"] = replace(info.history, thrust=np.full_like(info.history.t, 7.0))
    write_flight_csv(info, tmp_path / "flight.csv")
    assert set(_read(tmp_path / "flight.csv")[1]["thrust [N]"]) == {"7.0"}


def _synthetic(frame: LaunchFrame | None = None) -> SimulationResult:
    """A raw result (no scenario) with a layout, a scalar aux and a matrix aux nobody knows."""
    layout = State(
        kind="6dof",
        fields=(("pos", 3), ("vel", 3), ("quat", 4), ("wobble", 2), ("mass", 1)),
        n_state=13,
    )
    t = np.array([0.0, 0.5, 1.0])
    y = np.arange(39, dtype=float).reshape(1, 3, 13) / 7.0
    y[0, 1, 10] = np.nan
    trajectory = Trajectory(
        t=t,
        y=y,
        layout=layout,
        frame=frame or LaunchFrame(earth="flat", latitude=45.0, elevation=100.0),
        aux={"tank_pressure": np.array([[1.0 / 3.0, np.nan, 3.0]])},
    )
    # `Trajectory` refuses wider aux when built; the export takes them if that changes.
    trajectory.aux["estimate_cov"] = np.arange(12, dtype=float).reshape(1, 3, 2, 2)
    trajectory.aux["estimate_state"] = np.arange(6, dtype=float).reshape(1, 3, 2)
    provenance = Provenance("0", "unknown", 2, 0, {}, "rk4", 0.5)
    return SimulationResult(trajectory, EventLog(), {}, {}, provenance)


def test_unknown_states_and_aux_are_exported_without_an_invented_unit(tmp_path: Path) -> None:
    flight = _synthetic()
    write_flight_csv(flight, tmp_path / "flight.csv")
    header, columns = _read(tmp_path / "flight.csv")
    assert header == [
        "t [s]",
        "x_N [m]",
        "x_E [m]",
        "x_D [m]",
        "v_N [m/s]",
        "v_E [m/s]",
        "v_D [m/s]",
        "q_0 [-]",
        "q_1 [-]",
        "q_2 [-]",
        "q_3 [-]",
        "wobble_0",
        "wobble_1",
        "mass [kg]",
        "tank_pressure",
        "estimate_cov_0_0",
        "estimate_cov_0_1",
        "estimate_cov_1_0",
        "estimate_cov_1_1",
        "estimate_state_0",
        "estimate_state_1",
    ]
    _same(columns["wobble_0"], flight.trajectory.y[0, :, 10])
    _same(columns["tank_pressure"], flight.trajectory.aux["tank_pressure"][0])
    assert columns["tank_pressure"][1] == "nan"
    _same(columns["estimate_cov_1_0"], flight.trajectory.aux["estimate_cov"][0, :, 1, 0])


def test_without_a_frame_the_state_is_as_stored_and_no_name_is_special() -> None:
    flight = _synthetic()
    flight.trajectory.aux["cmd_stored"] = np.ones((1, 3))
    columns = flight_columns(replace(flight, trajectory=replace_frame(flight.trajectory, None)))
    assert {"pos_0 [m]", "vel_2 [m/s]", "cmd_stored"} <= set(columns)


def replace_frame(trajectory: Trajectory, frame: LaunchFrame | None) -> Trajectory:
    """`dataclasses.replace` would re-check the deliberately wide aux, so set it directly."""
    changed = copy.copy(trajectory)
    object.__setattr__(changed, "frame", frame)
    return changed


def test_changing_a_column_does_not_change_the_flight() -> None:
    flight = _synthetic()
    before = flight.trajectory.t.copy(), flight.trajectory.y.copy()
    for column in flight_columns(flight).values():
        column += 1.0
    np.testing.assert_array_equal(flight.trajectory.t, before[0])
    np.testing.assert_array_equal(flight.trajectory.y, before[1])


class _MovedFrame(LaunchFrame):
    """Stands for a frame whose site axes differ from the stored ones."""

    def position_site(self, t: np.ndarray, pos: np.ndarray) -> np.ndarray:
        return pos + 1000.0

    def velocity_site(self, t: np.ndarray, pos: np.ndarray, vel: np.ndarray) -> np.ndarray:
        return vel - 1000.0


def test_position_and_velocity_go_through_the_launch_frame() -> None:
    flight = _synthetic(_MovedFrame(earth="flat", latitude=45.0, elevation=100.0))
    columns = flight_columns(flight)
    y = flight.trajectory.y[0]
    np.testing.assert_array_equal(columns["x_N [m]"], y[:, 0] + 1000.0)
    np.testing.assert_array_equal(columns["v_D [m/s]"], y[:, 5] - 1000.0)


def test_an_aux_that_shares_a_name_but_not_the_values_is_kept(result: SimulationResult) -> None:
    other = np.full((1, result.trajectory.t.size), -1.0)
    aux = {**result.trajectory.aux, "speed": other}
    changed = replace(result, trajectory=replace(result.trajectory, aux=aux))
    columns = flight_columns(changed)
    np.testing.assert_array_equal(columns["speed [m/s]"], FlightInfo(changed).history.speed)
    np.testing.assert_array_equal(columns["speed_2 [m/s]"], other[0])


def test_an_ensemble_of_several_members_is_refused() -> None:
    flight = _synthetic()
    one = flight.trajectory
    two = Trajectory(t=one.t, y=np.concatenate([one.y, one.y]), layout=one.layout, frame=one.frame)
    with pytest.raises(ConfigError, match="one member"):
        flight_columns(replace(flight, trajectory=two))


def test_a_controlled_flight_has_what_the_loop_logged(tmp_path: Path) -> None:
    config = tomllib.loads(CONTROLLED.read_text(encoding="utf-8"))
    config.pop("dispersion")
    config["integration"].update({"max_step": 0.05, "duration": 8.0})
    config["airbrake"] = {
        "max_rate": 2.0,
        "drag": {"name": "linearized", "params": {"mach": [0.0, 0.9], "slope": [0.35, 0.55]}},
    }
    config["control"].pop("sensor")
    config["control"].update({"law": "airbrake-fixed", "gains": {"extension": 1.0}})
    result = api.run_simulation("flight", config)
    write_flight_csv(result, tmp_path / "flight.csv")
    header, columns = _read(tmp_path / "flight.csv")
    aux = result.trajectory.aux
    for name, key in {
        "control_command": "control_command",
        "estimated_height [m]": "estimated_height",
        "estimated_speed [m/s]": "estimated_speed",
        "airbrake_extension [-]": "airbrake_extension",
        "actuator_force [N]": "actuator_force",
    }.items():
        _same(columns[name], aux[key][0])
    assert max(_numbers(columns["actuator_force [N]"])) > 0.0
    assert not any(name.startswith("actuator_force_") for name in header)


# -- Monte Carlo ----------------------------------------------------------------------------------


def _study_config() -> dict:
    config = _config()
    config["integration"]["duration"] = 45.0  # some flights of this spread are still in the air
    return config


@pytest.fixture(scope="module")
def study() -> api.MonteCarloResult:
    study = api.run_monte_carlo(_study_config(), samples=12)
    assert study.failed and study.not_landed and study.statistics["landing_range"].count
    return study


def test_the_study_csv_has_a_row_for_every_sample(
    study: api.MonteCarloResult, tmp_path: Path
) -> None:
    write_study_csv(study, tmp_path / "study.csv")
    header, columns = _read(tmp_path / "study.csv")
    assert header[:3] == ["index", "rocket.dry_mass [kg]", "motor.thrust_curve.F factor [-]"]
    assert header[-2:] == ["status", "reason"]
    assert columns["index"] == [str(k) for k in range(study.samples)]
    _same(columns["rocket.dry_mass [kg]"], study.inputs["rocket.dry_mass"])
    _same(columns["apogee_agl [m]"], study.metrics["apogee_agl"])
    _same(columns["apogee_time [s]"], study.metrics["apogee_time"])
    _same(columns["landing_north [m]"], study.metrics["landing_north"])
    _same(columns["flight_time [s]"], study.metrics["flight_time"])
    reasons = {item.index: item.reason for item in study.failed}
    for k in range(study.samples):
        if k in reasons:
            assert (columns["status"][k], columns["reason"][k]) == ("failed", reasons[k])
        else:
            landed = np.isfinite(study.metrics["landing_range"][k])
            assert columns["status"][k] == ("ok" if landed else "not_landed")
            assert columns["reason"][k] == ""


def test_a_new_metric_and_an_unknown_input_appear_by_themselves(
    study: api.MonteCarloResult, tmp_path: Path
) -> None:
    extended = replace(
        study,
        metrics={**study.metrics, "wobble": np.zeros(12)},
        inputs={**study.inputs, "motor.cg_offset": np.zeros(12)},
        distributions={**study.distributions, "motor.cg_offset": {"normal": [0.1, 0.0]}},
    )
    write_study_csv(extended, tmp_path / "study.csv")
    header = _read(tmp_path / "study.csv")[0]
    assert {"wobble", "motor.cg_offset"} <= set(header)


def test_a_re_flown_sample_is_the_flight_of_the_study(
    study: api.MonteCarloResult, tmp_path: Path
) -> None:
    failed = study.failed[0].index
    good = next(k for k in range(12) if k not in {item.index for item in study.failed})
    paths = write_sample_csvs(_study_config(), study, tmp_path / "runs", [failed, good])
    assert [p.name for p in paths] == [f"sample_{good:02d}.csv"]
    columns = _read(paths[0])[1]
    apogee = max(_numbers(columns["altitude_agl [m]"]))
    # the metric is the refined apogee, between two samples
    assert apogee == pytest.approx(study.metrics["apogee_agl"][good], abs=0.05)


def test_all_samples_are_written_when_none_are_chosen(
    study: api.MonteCarloResult, tmp_path: Path
) -> None:
    paths = write_sample_csvs(_study_config(), study, tmp_path)
    assert len(paths) == study.succeeded


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda c: c.update(seed=c["seed"] + 1), "seed"),
        (lambda c: c["dispersion"]["fields"].pop("motor.thrust_curve.F"), "dispersion"),
        (lambda c: c["site"].update(rail_elevation=80.0), "apogee_agl"),
        # same apogee: it only changes what happens after it
        (lambda c: c["recovery"]["parachutes"][0].update(area=2.0), "landing|flight_time"),
    ],
)
def test_a_config_that_is_not_the_study_s_is_refused(
    study: api.MonteCarloResult, tmp_path: Path, change, message: str
) -> None:
    config = _study_config()
    change(config)
    with pytest.raises(ConfigError, match=message):
        write_sample_csvs(config, study, tmp_path)


def test_a_refused_config_leaves_no_files_behind(
    study: api.MonteCarloResult, tmp_path: Path
) -> None:
    good = [k for k in range(12) if k not in {item.index for item in study.failed}]
    speeds = study.metrics["landing_speed"].copy()
    speeds[good[1]] += 1.0  # the second file is the one that does not match
    other = replace(study, metrics={**study.metrics, "landing_speed": speeds})
    with pytest.raises(ConfigError, match="landing_speed"):
        write_sample_csvs(_study_config(), other, tmp_path, good[:2])
    assert not list(tmp_path.iterdir())


def _contents(directory: Path) -> dict[str, bytes]:
    return {path.name: path.read_bytes() for path in directory.iterdir()}


@pytest.mark.parametrize("matching", [True, False])
def test_files_from_before_the_call_are_left_alone(
    study: api.MonteCarloResult, tmp_path: Path, matching: bool
) -> None:
    good = [k for k in range(12) if k not in {item.index for item in study.failed}]
    write_sample_csvs(_study_config(), study, tmp_path, good[1:2])
    before = _contents(tmp_path)
    if not matching:
        speeds = study.metrics["landing_speed"].copy()
        speeds[good[1]] += 1.0
        study = replace(study, metrics={**study.metrics, "landing_speed": speeds})

    with pytest.raises(ConfigError, match="already exists"):
        write_sample_csvs(_study_config(), study, tmp_path, good[:2])
    assert _contents(tmp_path) == before


def test_a_repeated_index_is_written_once(study: api.MonteCarloResult, tmp_path: Path) -> None:
    good = [k for k in range(12) if k not in {item.index for item in study.failed}]
    paths = write_sample_csvs(_study_config(), study, tmp_path, [good[0], good[0], good[1]])
    assert [p.name for p in paths] == [f"sample_{k:02d}.csv" for k in good[:2]]


def test_a_repeated_index_with_a_mismatch_reports_the_mismatch(
    study: api.MonteCarloResult, tmp_path: Path
) -> None:
    good = [k for k in range(12) if k not in {item.index for item in study.failed}]
    speeds = study.metrics["landing_speed"].copy()
    speeds[good[1]] += 1.0
    other = replace(study, metrics={**study.metrics, "landing_speed": speeds})
    with pytest.raises(ConfigError, match="landing_speed"):
        write_sample_csvs(_study_config(), other, tmp_path, [good[0], good[0], good[1]])
    assert not list(tmp_path.iterdir())


def test_a_study_that_ends_before_apogee_is_exported_and_reported(tmp_path: Path) -> None:
    config = _study_config()
    config["integration"]["duration"] = 2.0
    study = api.run_monte_carlo(config, samples=3)
    write_study_csv(study, tmp_path / "study.csv")
    assert set(_read(tmp_path / "study.csv")[1]["apogee_time [s]"]) == {"nan"}
    assert study.succeeded
    assert len(write_sample_csvs(config, study, tmp_path / "runs")) == study.succeeded
    info = MonteCarloInfo(study)
    info.info_all()
    assert info.data_statistics()


def test_an_index_outside_the_study_is_refused(study: api.MonteCarloResult, tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="index"):
        write_sample_csvs(_study_config(), study, tmp_path, [12])


def test_importing_the_package_does_not_import_matplotlib() -> None:
    code = "import sys, rocket_physics.presentation; sys.exit('matplotlib' in sys.modules)"
    subprocess.run([sys.executable, "-c", code], check=True)
