"""DE-A4: planar 3DOF flights. The demo scenario is turned into a planar one with clearly
TEST-ONLY rigid-body numbers (damping, propellant inertia, a normal-force table); nothing here is
data of a real rocket. Axes are North, East, Down; the demo rail points East, so the plane is the
East-Down plane and its normal is along North."""

from __future__ import annotations

import copy
import math
import tomllib
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.dynamics.rail import rail_attitude, rail_plane_normal
from rocket_physics.errors import ModelError
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight_from_scenario
from rocket_physics.types.state import planar_state

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"

#: TEST-ONLY numbers: a stiff, well-damped, stable rocket (CP 0.4 m behind the CG).
TEST_C_MQ = -25.0
TEST_C_N_ALPHA = 12.0
TEST_X_CP = 1.0
TEST_PROPELLANT_INERTIA = {"roll": 0.0004, "pitch": 0.02}

HEADWIND = {"name": "uniform", "params": {"speed_m_s": 8.0, "direction_from_deg": 90.0}}
CROSSWIND = {"name": "uniform", "params": {"speed_m_s": 6.0, "direction_from_deg": 0.0}}


def _data(
    dynamics: str = "planar",
    *,
    wind: dict[str, Any] | None = None,
    elevation: float | None = None,
    max_step: float | None = None,
    stiffness: float = 1.0,
    damping: float = 1.0,
    x_cp: float = TEST_X_CP,
) -> dict[str, Any]:
    """The demo scenario with the rigid-body inputs of a planar flight. `stiffness` scales the
    normal-force slope (the weathercock limit), `damping` the damping derivative."""
    data = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = dynamics
    if wind is not None:
        data["environment"]["wind"] = wind
    if elevation is not None:
        data["site"]["rail_elevation"] = elevation
    if max_step is not None:
        data["integration"]["max_step"] = max_step
    if dynamics != "point":
        data["rocket"]["rigid_body"] = {
            "c_mq": TEST_C_MQ * damping,
            "normal_force": "table",
            "normal_force_table": {
                "mach": [0.0, 3.0],
                "c_n_alpha": [TEST_C_N_ALPHA * stiffness] * 2,
                "x_cp": [x_cp, x_cp],
            },
        }
        data["motor"]["propellant_inertia"] = TEST_PROPELLANT_INERTIA
    return data


def _run(data: dict[str, Any], duration: float = 30.0) -> Any:
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    return run_flight_from_scenario(
        Scenario.validate(data),
        registry,
        flight_duration_s=duration,  # type: ignore[arg-type]
    )


# -- the model runs -----------------------------------------------------------------------------


def test_a_planar_scenario_runs_with_the_14_column_layout() -> None:
    result = _run(_data(), 10.0)
    trajectory = result.trajectory
    assert trajectory.layout == planar_state()
    assert trajectory.y.shape[-1] == 14
    assert result.metrics["apogee"] > 100.0
    assert "rail_exit" in {e.kind for e in result.events.events}


def test_the_flight_starts_on_the_rail_with_the_body_along_it() -> None:
    result = _run(_data(), 1.0)
    trajectory = result.trajectory
    assert trajectory.aux["axis_elevation"][0, 0] == pytest.approx(math.radians(85.0))
    assert trajectory.aux["axis_azimuth"][0, 0] == pytest.approx(math.radians(90.0))
    np.testing.assert_array_equal(trajectory.y[0, 0, 11:14], 0.0)  # no body rate at ignition


def test_a_vertical_flight_without_wind_gives_the_apogee_of_the_point_mass() -> None:
    point = _run(_data("point", elevation=90.0), 15.0)
    with pytest.warns(UserWarning, match="tail-first"):  # it falls back nose up, as it was left
        planar = _run(_data("planar", elevation=90.0), 15.0)
    assert planar.metrics["apogee"] == pytest.approx(point.metrics["apogee"], rel=1e-9)
    climbing = planar.trajectory.t <= planar.metrics["apogee_time"]
    assert np.max(planar.trajectory.aux["alpha_total"][0, climbing]) < 1e-9


def test_the_rail_phase_is_the_point_mass_bit_for_bit() -> None:
    point = _run(_data("point"), 3.0)
    planar = _run(_data("planar"), 3.0)
    assert planar.metrics["rail_exit_speed"] == point.metrics["rail_exit_speed"]
    exit_time = next(e.time for e in planar.events.events if e.kind == "rail_exit")
    on_rail = planar.trajectory.t < exit_time
    np.testing.assert_array_equal(
        planar.trajectory.y[0, on_rail, 0:7], point.trajectory.y[0, on_rail, 0:7]
    )


# -- the plane ----------------------------------------------------------------------------------


def test_the_flight_stays_in_the_plane_and_the_wind_across_it_is_dropped() -> None:
    result = _run(_data(wind=CROSSWIND), 10.0)
    trajectory = result.trajectory
    normal = rail_plane_normal(90.0)
    pos = trajectory.y[0, :, 0:3]
    np.testing.assert_allclose(pos @ normal, 0.0, atol=1e-9)
    # the body's y axis stays on the normal and its axis stays in the plane
    axes = rotation_matrix(trajectory.y[0, :, 7:11])
    np.testing.assert_allclose(axes[:, :, 1], np.broadcast_to(normal, pos.shape), atol=1e-12)
    np.testing.assert_allclose(axes[:, :, 0] @ normal, 0.0, atol=1e-12)
    # the wind blows along North, which is the plane normal: all of it is dropped, and logged
    assert np.max(np.abs(trajectory.aux["crosswind_dropped"][0])) == pytest.approx(6.0)
    assert np.max(np.abs(trajectory.aux["out_of_plane_force"][0])) < 1e-9


def test_wind_across_the_plane_does_not_change_the_flight() -> None:
    calm = _run(_data(), 10.0)
    crosswind = _run(_data(wind=CROSSWIND), 10.0)
    np.testing.assert_allclose(crosswind.trajectory.y, calm.trajectory.y, rtol=1e-12, atol=1e-12)


def test_the_body_rate_stays_about_the_plane_normal() -> None:
    result = _run(_data(wind=HEADWIND), 12.0)
    omega = result.trajectory.y[0, :, 11:14]
    np.testing.assert_array_equal(omega[:, [0, 2]], 0.0)
    assert np.max(np.abs(omega[:, 1])) > 0.01  # the wind did turn the rocket


def test_the_static_margin_at_ignition_is_the_cp_behind_the_cg_in_calibers() -> None:
    result = _run(_data(), 1.0)
    x_cg = (5.0 * 0.6 + 0.5 * 0.7) / 5.5  # dry and propellant stations of the demo rocket
    margin = (TEST_X_CP - x_cg) / 0.15957691216057307
    assert result.trajectory.aux["static_margin"][0, 0] == pytest.approx(margin, rel=1e-9)


# -- attitude on the rail and in the plane ------------------------------------------------------


def test_rail_attitude_puts_the_axis_along_the_rail_and_y_on_the_normal() -> None:
    from rocket_physics.dynamics.frames import rail_direction_ned

    rail = rail_direction_ned(85.0, 90.0)[np.newaxis]
    normal = rail_plane_normal(90.0)
    axes = rotation_matrix(rail_attitude(rail, normal))[0]
    np.testing.assert_allclose(axes[:, 0], rail[0], atol=1e-15)
    np.testing.assert_allclose(axes[:, 1], normal, atol=1e-15)
    np.testing.assert_allclose(axes[:, 2], np.cross(axes[:, 0], axes[:, 1]), atol=1e-15)


def test_a_vertical_rail_has_a_defined_attitude() -> None:
    from rocket_physics.dynamics.frames import rail_direction_ned

    rail = rail_direction_ned(90.0, 33.0)[np.newaxis]
    axes = rotation_matrix(rail_attitude(rail, rail_plane_normal(33.0)))[0]
    np.testing.assert_allclose(axes[:, 0], [0.0, 0.0, -1.0], atol=1e-15)
    np.testing.assert_allclose(np.linalg.det(axes), 1.0)


def test_holding_the_plane_is_idempotent_and_keeps_the_attitude_a_unit_quaternion() -> None:
    from rocket_physics.dynamics.rigid_body import hold_in_plane

    rng = np.random.default_rng(3)
    normal = rail_plane_normal(33.0)
    y = np.zeros((4, 14))
    y[:, 7:11] = rng.normal(size=(4, 4))  # any attitude, not in the plane
    y[:, 11:14] = rng.normal(size=(4, 3))  # any body rate
    held = hold_in_plane(y, normal)
    axes = rotation_matrix(held[:, 7:11])
    np.testing.assert_allclose(np.linalg.norm(held[:, 7:11], axis=-1), 1.0, atol=1e-12)
    np.testing.assert_allclose(axes[:, :, 1], np.broadcast_to(normal, (4, 3)), atol=1e-12)
    np.testing.assert_array_equal(held[:, [11, 13]], 0.0)
    np.testing.assert_allclose(held[:, 12], y[:, 12])
    np.testing.assert_allclose(hold_in_plane(held, normal), held, atol=1e-12)


# -- outputs ------------------------------------------------------------------------------------


def test_the_flight_logs_angle_of_attack_cp_cg_and_the_static_margin() -> None:
    result = _run(_data(wind=HEADWIND), 10.0)
    aux = result.trajectory.aux
    for name in (
        "alpha",
        "beta",
        "alpha_total",
        "mach",
        "dynamic_pressure",
        "x_cg",
        "x_cp",
        "static_margin",
        "pitch_moment",
        "pitch_rate",
        "crosswind_dropped",
        "out_of_plane_force",
    ):
        assert aux[name].shape == result.trajectory.y.shape[:2], name
    assert np.all(aux["x_cp"][0] == TEST_X_CP)
    assert aux["x_cg"][0, 0] > aux["x_cg"][0, -1] - 1e-12  # the CG moves forward as it burns
    np.testing.assert_allclose(aux["beta"], 0.0, atol=1e-12)  # a planar flight does not sideslip
    assert np.all(aux["static_margin"][0] > 0.0)


def test_the_flight_history_carries_the_body_series_of_a_planar_run() -> None:
    from rocket_physics.simulations.flight_history import flight_history

    data = _data(wind=HEADWIND)
    registry = ModelRegistry()
    register_builtin_adapters(registry)
    scenario = Scenario.validate(data)
    result = run_flight_from_scenario(scenario, registry, flight_duration_s=10.0)
    history = flight_history(scenario, registry, result)
    np.testing.assert_array_equal(
        history.body["static_margin"], result.trajectory.aux["static_margin"][0]
    )
    assert {"alpha", "x_cp", "x_cg", "pitch_moment"} <= history.to_dict().keys()
    point = run_flight_from_scenario(
        Scenario.validate(_data("point")), registry, flight_duration_s=3.0
    )
    assert flight_history(Scenario.validate(_data("point")), registry, point).body == {}


# -- a canopy takes the attitude away -----------------------------------------------------------


def _with_canopy(data: dict[str, Any]) -> dict[str, Any]:
    data = copy.deepcopy(data)
    data["recovery"] = {"parachutes": [{"drag_coefficient": 1.5, "area": 0.5}]}
    return data


def test_a_canopy_releases_the_attitude_and_the_rocket_lands_as_a_point_mass() -> None:
    planar = _run(_with_canopy(_data(wind=HEADWIND)), 40.0)
    point = _run(_with_canopy(_data("point", wind=HEADWIND)), 40.0)
    events = {e.kind: e.time for e in planar.events.events}
    assert events["attitude_released"] == pytest.approx(events["parachute_open"])
    after = planar.trajectory.t > events["attitude_released"]
    omega = planar.trajectory.y[0, after, 11:14]
    np.testing.assert_array_equal(omega, 0.0)
    quat = planar.trajectory.y[0, after, 7:11]
    np.testing.assert_allclose(quat, np.broadcast_to(quat[0], quat.shape), atol=1e-12)  # held
    assert planar.landings[0] is not None
    # the descent is the point mass's: it settles to the same terminal speed under the canopy
    # (the ground speed also holds the drift with the wind, which the start of the descent sets)
    assert planar.landings[0].speed == pytest.approx(point.landings[0].speed, rel=0.05)
    assert math.isnan(
        planar.trajectory.aux["alpha"][0, -1]
    )  # no attitude to read after the release


def test_a_point_mass_has_no_attitude_to_release() -> None:
    point = _run(_with_canopy(_data("point")), 120.0)
    assert "attitude_released" not in {e.kind for e in point.events.events}


# -- the step must resolve the pitch oscillation ------------------------------------------------


def test_a_step_too_long_for_the_pitch_oscillation_is_refused_with_the_fix() -> None:
    data = _data(wind=HEADWIND, max_step=0.2)
    with pytest.raises(ModelError, match=r"integration\.max_step to at most"):
        _run(data, 10.0)


# -- a statically unstable rocket is allowed, with a warning ------------------------------------


def test_a_cp_forward_of_the_cg_warns_at_rail_exit() -> None:
    with pytest.warns(UserWarning, match="statically unstable"):
        result = _run(_data(x_cp=0.3, max_step=0.002), 1.5)
    assert result.trajectory.aux["static_margin"][0, 0] < 0.0


# -- the weathercock limit ----------------------------------------------------------------------


def test_a_stiffer_rocket_follows_the_wind_more_like_a_point_mass() -> None:
    """A larger `C_Na` turns the axis into the relative wind faster, so the planar flight
    approaches the point mass's, which turns at once. The error shrinks slowly (the time to turn
    after the rail goes as `1 / sqrt(C_Na)`, and a small difference in direction is amplified by
    the thrust that follows it), so the check is on the position under power, 3 s into a flight
    with strong thrust (a flip at apogee leaves the small-angle aerodynamics, see the warning)."""

    def under_power(dynamics: str, stiffness: float = 1.0) -> np.ndarray:
        data = _data(
            dynamics,
            wind={"name": "uniform", "params": {"speed_m_s": 4.0, "direction_from_deg": 90.0}},
            elevation=88.0,
            max_step=0.01 / math.sqrt(stiffness),
            stiffness=stiffness,
        )
        data["motor"]["thrust_curve"]["F"] = [3.0 * f for f in data["motor"]["thrust_curve"]["F"]]
        return _run(data, 3.0).trajectory.y[0, -1, 0:3]

    point = under_power("point")
    errors = [np.linalg.norm(under_power("planar", k) - point) for k in (1.0, 4.0, 16.0)]
    assert errors[0] > errors[1] > errors[2]
    assert errors[2] < 0.6 * errors[0]
