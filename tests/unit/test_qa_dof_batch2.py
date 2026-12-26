"""QA batch 2 (dof-ekf): the flight export and the history on planar and 6DOF flights after the
rebase onto the flight-export work, plus guards found by probing. Numbers are recomputed here from
the raw trajectory, not through the code's own helpers."""

from __future__ import annotations

import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import rocket_physics.api as api
from rocket_physics.errors import ModelError
from rocket_physics.presentation import FlightInfo, write_flight_csv
from rocket_physics.presentation.csv_export import flight_columns

DEMO = Path(__file__).resolve().parent.parent / "data" / "demo_rocket.toml"
BODY_SERIES = ("alpha", "beta", "alpha_total", "x_cg", "x_cp", "static_margin")


def _data(dynamics: str) -> dict[str, Any]:
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = dynamics
    if dynamics != "point":
        data["rocket"]["rigid_body"] = {
            "c_mq": -25.0,
            "c_lp": -0.5,
            "normal_force": "table",
            "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
        }
        data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    return data


def _fly(dynamics: str) -> Any:
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # tail-first near apogee warns; not what is tested here
        return api.run_simulation("flight", _data(dynamics))


def _name(header: str) -> str:
    return header.partition(" [")[0]


@pytest.fixture(scope="module", params=["point", "planar", "6dof"])
def flight(request: pytest.FixtureRequest) -> tuple[str, Any]:
    return request.param, _fly(request.param)


def test_flight_columns_work_on_every_dynamics(flight: tuple[str, Any]) -> None:
    dynamics, result = flight
    columns = flight_columns(result)
    names = {_name(h) for h in columns}
    assert {"t", "x_N", "x_E", "x_D", "v_N", "v_E", "v_D", "mass", "mach", "body_drag"} <= names
    rigid = {"q_0", "q_1", "q_2", "q_3", "omega_x", "omega_y", "omega_z"}
    assert (rigid <= names) == (dynamics != "point")
    assert (set(BODY_SERIES) <= names) == (dynamics != "point")
    lengths = {len(v) for v in columns.values()}
    assert len(lengths) == 1


def test_the_point_columns_of_a_rigid_flight_are_read_from_the_right_state_columns(
    flight: tuple[str, Any],
) -> None:
    """The first seven state columns are pos, vel, mass in every layout (flight_history reads them
    by position); check that against the layout and against the CSV."""
    _, result = flight
    trajectory = result.trajectory
    slices = trajectory.layout.slices
    assert (slices["pos"], slices["vel"], slices["mass"]) == (slice(0, 3), slice(3, 6), slice(6, 7))
    history = FlightInfo(result).history
    y = trajectory.y[0]
    np.testing.assert_allclose(history.mass, y[:, 6])
    np.testing.assert_allclose(history.speed, np.linalg.norm(y[:, 3:6], axis=1))
    columns = flight_columns(result)
    by_name = {_name(h): v for h, v in columns.items()}
    np.testing.assert_allclose(by_name["mass"], y[:, 6])
    speed = np.sqrt(by_name["v_N"] ** 2 + by_name["v_E"] ** 2 + by_name["v_D"] ** 2)
    np.testing.assert_allclose(speed, history.speed, rtol=1e-9)


def test_rigid_flight_csv_has_attitude_rate_and_angle_columns(tmp_path: Path) -> None:
    for dynamics in ("planar", "6dof"):
        path = tmp_path / f"{dynamics}.csv"
        write_flight_csv(_fly(dynamics), path)
        header = path.read_text(encoding="utf-8").splitlines()[0].split(",")
        names = {_name(h) for h in header}
        assert {"q_0", "omega_y", "alpha_total", "static_margin"} <= names, dynamics


def test_planar_and_6dof_csv_agree_without_crosswind() -> None:
    planar, sixdof = flight_columns(_fly("planar")), flight_columns(_fly("6dof"))
    # planar alone reports what its plane lock drops: the crosswind and the out-of-plane force
    extra = [h for h in planar if h not in sixdof]
    assert {_name(h) for h in extra} == {"crosswind_dropped", "out_of_plane_force"}
    assert [h for h in planar if h in sixdof] == list(sixdof)
    for name in sixdof:
        np.testing.assert_allclose(planar[name], sixdof[name], rtol=1e-8, atol=1e-8, err_msg=name)


def test_a_planar_step_too_long_for_the_damping_gives_a_readable_error() -> None:
    data = _data("planar")
    data["rocket"]["rigid_body"]["c_mq"] = -1.0e6
    with pytest.raises(ModelError, match="max_step"):
        api.run_simulation("flight", data)


def test_a_6dof_step_too_long_for_the_roll_or_pitch_damping_gives_a_readable_error() -> None:
    for key, value in (("c_lp", -1.0e5), ("c_mq", -1.0e6)):
        data = _data("6dof")
        data["rocket"]["rigid_body"][key] = value
        with pytest.raises(ModelError, match=r"max_step.*"):
            api.run_simulation("flight", data)


def test_tail_first_flight_near_apogee_is_brief_and_slow() -> None:
    """A4 risk: the axial force is -q S C_A e_x at any angle, so flow from behind pushes the
    rocket along its motion. A ballistic stable rocket is tail-first only around apogee."""
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        result = api.run_simulation("flight", _data("planar"))
    assert any("tail-first" in str(w.message) for w in caught)
    history = FlightInfo(result).history
    alpha = np.degrees(history.body["alpha_total"])
    over = alpha > 90.0
    assert over.any()
    duration = history.t[over][-1] - history.t[over][0]
    assert duration < 1.0
    assert alpha.max() < 120.0
    # the dynamic pressure there is a small part of the flight's maximum
    assert history.dynamic_pressure[over].max() < 0.1 * history.dynamic_pressure.max()
