"""DE-R1: reducing a full state to a planar start, and starting a flight in the middle.

The geometry tests use hand-computed numbers; the flight tests compare with a run that needs no
reduction (the 3D point mass in a uniform wind: exact by Galilean invariance; the pre-reduction
full run for a start in the middle). Axes are North, East, Down."""

from __future__ import annotations

import math
import tomllib
import warnings
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from flight_helpers import FlatGravity

from rocket_physics.config.scenario import Scenario
from rocket_physics.dynamics.attitude import quat_from_matrix, rotation_matrix
from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.errors import ConfigError
from rocket_physics.models.registry import ModelRegistry, register_builtin_adapters
from rocket_physics.simulations.flight import run_flight
from rocket_physics.simulations.reduction import (
    METHODS,
    PlanarStart,
    reduce,
    wind_from_attitude,
)
from rocket_physics.simulations.scenario_models import (
    dynamics_from_scenario,
    resolve_scenario_models,
)
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import SimulationResult

FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=0.0)
UP = np.array([[0.0, 0.0, -1.0]])
DOWN_AXIS = np.array([0.0, 0.0, 1.0])
MASS = 6.0
K = 0.0015  # drag = K v^2


def _drag(t: float, altitude: float, speed: np.ndarray) -> np.ndarray:
    return K * np.asarray(speed) ** 2


def _state(
    pos: tuple[float, float, float],
    vel: tuple[float, float, float],
    x_b: np.ndarray,
    y_b: np.ndarray,
    omega_b: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    """A 6DOF state row `(14,)` with the body axes `x_b`, `y_b` (unit, orthogonal)."""
    z_b = np.cross(x_b, y_b)
    y = np.zeros(14)
    y[0:3], y[3:6], y[6] = pos, vel, MASS
    y[7:11] = quat_from_matrix(np.stack([x_b, y_b, z_b], axis=-1))
    y[11:14] = omega_b
    return y


def _unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v)


def _fly_point(
    y0: np.ndarray, air_velocity: Any = None, t_end: float = 40.0, dt: float = 0.01
) -> SimulationResult:
    return run_flight(
        FRAME,
        y0,
        np.linspace(0.0, t_end, int(round(t_end / dt)) + 1),
        rail_direction=UP,
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=_drag,
        mass_flow_rate=lambda t: 0.0,
        air_velocity=air_velocity,
        stop_at="apogee",
    )


# -- the geometry -------------------------------------------------------------------------------


@pytest.mark.parametrize("method", METHODS)
def test_a_state_already_in_the_plane_is_returned_unchanged(method: str) -> None:
    e_p = np.array([0.0, 1.0, 0.0])  # East: the plane of azimuth 90 degrees, n = (-1, 0, 0)
    n = np.array([-1.0, 0.0, 0.0])
    x_b = _unit(0.8 * e_p - 0.6 * DOWN_AXIS)
    state = _state((5.0, 100.0, -300.0), (0.0, 40.0, -55.0), x_b, n, (0.0, 0.7, 0.0))
    start = reduce(state, None, method, rail_azimuth_deg=90.0, t=3.5)  # type: ignore[arg-type]
    np.testing.assert_allclose(start.y0[0], state, atol=1e-14)
    np.testing.assert_allclose(start.plane_normal, n, atol=1e-15)
    assert start.t0 == 3.5
    r = start.report
    for dropped in (
        r.crosswind_dropped,
        r.ground_velocity_dropped,
        r.air_velocity_dropped,
        r.sideslip_dropped,
        r.attitude_dropped,
        r.yaw_rate_dropped,
        r.roll_rate,
    ):
        assert dropped == pytest.approx(0.0, abs=1e-12)
    assert r.fallback is None


def test_reducing_twice_is_reducing_once() -> None:
    x_b = _unit(np.array([0.9, 0.2, -0.4]))
    y_b = _unit(np.cross(DOWN_AXIS, x_b))
    state = _state((10.0, -20.0, -400.0), (30.0, 40.0, -120.0), x_b, y_b, (1.0, 0.3, -0.2))
    wind = np.array([3.0, -4.0, 0.0])
    once = reduce(state, wind)
    twice = reduce(once.y0[0], once.wind)
    np.testing.assert_allclose(twice.y0, once.y0, atol=1e-12)
    np.testing.assert_allclose(twice.plane_normal, once.plane_normal, atol=1e-12)
    assert twice.report.air_velocity_dropped == pytest.approx(0.0, abs=1e-12)


def test_the_report_measures_what_the_air_relative_reduction_dropped() -> None:
    # v = (30, 40, -100), wind (3, -4, 0): v_rel = (27, 44, -100), |v_rel,h| = sqrt(27^2 + 44^2).
    horizontal = math.hypot(27.0, 44.0)
    e_p = np.array([27.0, 44.0, 0.0]) / horizontal
    n = np.array([-e_p[1], e_p[0], 0.0])
    # The axis: 0.2 out of the plane (sideslip), the rest in it, and a body rate with a yaw part.
    x_b = _unit(0.9 * e_p - 0.4 * DOWN_AXIS + 0.2 * n)
    x_p = _unit(0.9 * e_p - 0.4 * DOWN_AXIS)
    y_b = _unit(n - (n @ x_b) * x_b)
    omega_b = (2.0, 0.3, -0.1)
    state = _state((0.0, 0.0, -500.0), (30.0, 40.0, -100.0), x_b, y_b, omega_b)
    start = reduce(state, np.array([3.0, -4.0, 0.0]), "air-relative")
    r = start.report

    np.testing.assert_allclose(start.plane_direction, e_p, atol=1e-14)
    assert r.crosswind_dropped == pytest.approx((3.0 * -44.0 + -4.0 * 27.0) / horizontal)
    assert r.ground_velocity_dropped == pytest.approx((-30.0 * 44.0 + 40.0 * 27.0) / horizontal)
    assert r.air_velocity_dropped == pytest.approx(0.0, abs=1e-12)
    assert r.sideslip_dropped == pytest.approx(math.asin(0.2 / math.sqrt(1.01)))
    assert r.attitude_dropped == pytest.approx(math.acos(math.sqrt(0.97 / 1.01)))
    omega_ned = rotation_matrix(state[7:11]) @ np.array(omega_b)
    z_p = np.cross(x_p, n)
    assert r.yaw_rate_dropped == pytest.approx(float(omega_ned @ z_p))
    assert start.y0[0, 12] == pytest.approx(float(omega_ned @ n))
    assert r.roll_rate == 2.0
    assert r.airspeed == pytest.approx(math.sqrt(27.0**2 + 44.0**2 + 100.0**2))
    assert r.airspeed_planar == pytest.approx(r.airspeed)  # R3 keeps the airspeed exactly
    # The planar velocity: in-plane ground velocity and Down kept.
    np.testing.assert_allclose(start.y0[0, 3:6], (30 * e_p[0] + 40 * e_p[1]) * e_p + [0, 0, -100.0])
    # The planar axis is the projection, its y_b is the normal.
    R = rotation_matrix(start.y0[0, 7:11])
    np.testing.assert_allclose(R[:, 0], x_p, atol=1e-14)
    np.testing.assert_allclose(R[:, 1], n, atol=1e-14)


def test_the_ground_velocity_method_loses_the_crosswind_from_the_airspeed() -> None:
    # Ground velocity (30, 40) is along (0.6, 0.8), n = (-0.8, 0.6); the wind (3, -4) has
    # w . n = -4.8 across it: the planar model sees an air-relative velocity 4.8 m/s too small.
    x_b = _unit(np.array([0.6, 0.8, -1.0]))
    y_b = _unit(np.cross(DOWN_AXIS, x_b))
    state = _state((0.0, 0.0, -500.0), (30.0, 40.0, -100.0), x_b, y_b)
    wind = np.array([3.0, -4.0, 0.0])
    ground = reduce(state, wind, "ground-velocity").report
    air = reduce(state, wind, "air-relative").report
    assert ground.ground_velocity_dropped == pytest.approx(0.0, abs=1e-12)
    assert ground.crosswind_dropped == pytest.approx(-4.8)
    assert ground.air_velocity_dropped == pytest.approx(4.8)
    assert ground.airspeed == pytest.approx(air.airspeed)
    assert ground.airspeed_planar < ground.airspeed
    assert ground.airspeed_planar == pytest.approx(
        math.sqrt((30 * 0.6 + 40 * 0.8 - (3 * 0.6 - 4 * 0.8)) ** 2 + 100.0**2)
    )
    assert air.airspeed_planar == pytest.approx(air.airspeed)


def test_without_wind_the_air_relative_plane_is_the_ground_velocity_plane() -> None:
    x_b = _unit(np.array([0.6, 0.8, -1.0]))
    y_b = _unit(np.cross(DOWN_AXIS, x_b))
    state = _state((0.0, 0.0, -500.0), (30.0, 40.0, -100.0), x_b, y_b)
    a, g = reduce(state, None, "air-relative"), reduce(state, None, "ground-velocity")
    np.testing.assert_array_equal(a.y0, g.y0)
    np.testing.assert_array_equal(a.plane_normal, g.plane_normal)


def test_the_launch_plane_is_the_rail_azimuth_whatever_the_velocity() -> None:
    x_b = _unit(np.array([0.6, 0.8, -1.0]))
    y_b = _unit(np.cross(DOWN_AXIS, x_b))
    state = _state((0.0, 0.0, -500.0), (30.0, 40.0, -100.0), x_b, y_b)
    start = reduce(state, None, "launch-plane", rail_azimuth_deg=90.0)
    np.testing.assert_allclose(start.plane_normal, [-1.0, 0.0, 0.0], atol=1e-15)
    assert start.report.ground_velocity_dropped == pytest.approx(-30.0)  # v . n, n = -North
    np.testing.assert_allclose(start.y0[0, 3:6], [0.0, 40.0, -100.0], atol=1e-12)


def test_with_no_horizontal_velocity_the_plane_is_the_axis_then_the_rail() -> None:
    tilted = _unit(np.array([0.0, 0.5, -1.0]))
    y_b = _unit(np.cross(DOWN_AXIS, tilted))
    start = reduce(_state((0, 0, -50.0), (0.0, 0.0, -30.0), tilted, y_b), None)
    assert start.report.fallback is not None and "axis" in start.report.fallback
    np.testing.assert_allclose(start.plane_direction, [0.0, 1.0, 0.0])
    vertical = _state((0, 0, -50.0), (0.0, 0.0, -30.0), -DOWN_AXIS, np.array([0.0, 1.0, 0.0]))
    start = reduce(vertical, None, rail_azimuth_deg=90.0)
    assert start.report.fallback is not None and "rail" in start.report.fallback
    np.testing.assert_allclose(start.plane_direction, [0.0, 1.0, 0.0], atol=1e-15)


def test_a_point_mass_state_gets_an_axis_along_the_air_relative_velocity() -> None:
    state = np.array([0.0, 0.0, -500.0, 30.0, 40.0, -100.0, MASS])
    start = reduce(state, np.array([3.0, -4.0, 0.0]))
    v_rel = np.array([27.0, 44.0, -100.0])
    np.testing.assert_allclose(rotation_matrix(start.y0[0, 7:11])[:, 0], _unit(v_rel), atol=1e-14)
    np.testing.assert_array_equal(start.y0[0, 11:14], 0.0)
    assert start.report.sideslip_dropped == pytest.approx(0.0, abs=1e-12)


def test_a_profile_hint_is_read_at_the_altitude_of_the_state() -> None:
    state = np.array([0.0, 0.0, -500.0, 30.0, 40.0, -100.0, MASS])
    start = reduce(state, lambda h: np.array([h / 100.0, 0.0, 0.0]), frame=FRAME)  # 5 m/s North
    assert start.report.airspeed == pytest.approx(math.sqrt(25.0**2 + 40.0**2 + 100.0**2))
    assert start.wind is not None
    np.testing.assert_allclose(
        start.wind(500.0) @ start.plane_direction, 5.0 * start.plane_direction[0]
    )


def test_a_profile_hint_is_read_at_the_height_above_the_pad_not_the_site_altitude() -> None:
    high_site = LaunchFrame(earth="flat", latitude=39.0, elevation=1400.0)
    state = np.array([0.0, 0.0, -500.0, 30.0, 40.0, -100.0, MASS])
    profile = lambda h: np.array([h / 100.0, 0.0, 0.0])  # noqa: E731  5 m/s North at 500 m
    start = reduce(state, profile, frame=high_site)
    assert start.report.airspeed == pytest.approx(math.sqrt(25.0**2 + 40.0**2 + 100.0**2))
    assert start.wind is not None
    np.testing.assert_allclose(
        start.wind(500.0) @ start.plane_direction, 5.0 * start.plane_direction[0]
    )
    # the planar run reads the same profile at the same height
    pos = np.array([[0.0, 0.0, -500.0]])
    wind = start.air_velocity(high_site)
    assert wind is not None
    np.testing.assert_allclose(
        wind(0.0, pos)[0] @ start.plane_direction, 5.0 * start.plane_direction[0]
    )


def test_a_bad_method_or_state_is_refused() -> None:
    with pytest.raises(ConfigError, match="method"):
        reduce(np.zeros(14), None, "nearest")  # type: ignore[arg-type]
    with pytest.raises(ConfigError, match="columns"):
        reduce(np.zeros(9))


def test_the_shear_bound_is_the_squared_crosswind_change_over_the_airspeed() -> None:
    # Climbing at 98.0665 m/s: the point-mass apogee is 490.33 m above, where a profile
    # w_N(h) = 0.01 h (across the plane of an East flight) is 4.9033 m/s stronger than at the start.
    x_b = np.array([0.0, 1.0, 0.0])
    state = _state((0.0, 0.0, -1000.0), (0.0, 50.0, -98.0665), x_b, np.array([-1.0, 0.0, 0.0]))
    start = reduce(state, lambda h: np.array([0.01 * h, 0.0, 0.0]), frame=FRAME)
    climb = 98.0665**2 / (2.0 * 9.80665)
    # At the start the wind is 10 m/s North: v_rel = (-10, 50), |v_rel,h| = sqrt(2600), and the
    # plane's normal has the North component -50 / sqrt(2600).
    speed = math.sqrt(2600.0)
    change = 0.01 * climb * 50.0 / speed
    assert start.report.shear_bound == pytest.approx((change / speed) ** 2, rel=1e-9)
    assert reduce(state, np.array([5.0, 0.0, 0.0])).report.shear_bound is None


def test_wind_from_attitude_returns_the_horizontal_wind_that_leaves_no_angle_of_attack() -> None:
    wind = np.array([4.0, -2.0, 0.0])
    axis = _unit(np.array([0.3, 0.2, -0.9]))
    velocity = wind + 80.0 * axis  # flying along its axis through the moving air
    np.testing.assert_allclose(wind_from_attitude(velocity, axis), wind, atol=1e-12)
    with pytest.raises(ConfigError, match="horizontal"):
        wind_from_attitude(velocity, np.array([1.0, 0.0, -0.1]))


# -- flights ------------------------------------------------------------------------------------

#: Mid-ascent: 500 m up, 130 m/s total, a crosswind of 12 m/s from the West.
CLIMB = np.array([[0.0, 0.0, -500.0, 30.0, 40.0, -120.0, MASS]])
WIND = np.array([0.0, 12.0, 0.0])


def _uniform(wind: np.ndarray) -> Any:
    return lambda t, pos: np.broadcast_to(wind, np.shape(pos)).copy()


def _reduced_apogee(method: str, hint: Any, wind_in_truth: np.ndarray) -> float:
    start = reduce(CLIMB[0], hint, method, frame=FRAME, rail_azimuth_deg=0.0)  # type: ignore[arg-type]
    result = _fly_point(start.point_state, start.air_velocity(FRAME))
    return result.metrics["apogee"]


def test_the_air_relative_plane_gives_the_3d_point_mass_apogee_in_a_uniform_wind() -> None:
    truth = _fly_point(CLIMB, _uniform(WIND)).metrics["apogee"]
    air = _reduced_apogee("air-relative", WIND, WIND)
    assert air == pytest.approx(truth, rel=1e-10)
    # The ground-velocity plane, the launch plane and a prediction without the wind all miss it.
    ground = _reduced_apogee("ground-velocity", WIND, WIND)
    launch = _reduced_apogee("launch-plane", WIND, WIND)
    no_wind = _reduced_apogee("ground-velocity", None, WIND)
    for other in (ground, launch, no_wind):
        assert abs(other - truth) > 1e-3
    assert abs(truth - _fly_point(CLIMB).metrics["apogee"]) > 1e-3  # the wind matters here


def test_without_wind_every_plane_that_holds_the_velocity_gives_the_same_apogee() -> None:
    truth = _fly_point(CLIMB).metrics["apogee"]
    for method in ("air-relative", "ground-velocity"):
        assert _reduced_apogee(method, None, np.zeros(3)) == pytest.approx(truth, rel=1e-10)


def test_under_shear_the_air_relative_error_stays_inside_the_bound() -> None:
    """A crosswind that grows with height: the reduction error in apogee is below
    `eps_D` times the height the drag takes off the vacuum apogee."""

    def profile(h: float) -> np.ndarray:
        return np.array([0.0, 6.0 * math.tanh(h / 800.0) + 2.0, 0.0])

    def air(t: float, pos: np.ndarray) -> np.ndarray:
        h = -np.asarray(pos)[..., 2]
        return np.stack([np.zeros_like(h), 6.0 * np.tanh(h / 800.0) + 2.0, np.zeros_like(h)], -1)

    truth = _fly_point(CLIMB, air).metrics["apogee"]
    start = reduce(CLIMB[0], profile, frame=FRAME)
    predicted = _fly_point(start.point_state, start.air_velocity(FRAME)).metrics["apogee"]
    start_height = 500.0
    vacuum = start_height + 120.0**2 / (2.0 * 9.80665)
    drag_loss = vacuum - truth
    assert start.report.shear_bound is not None
    assert abs(predicted - truth) <= start.report.shear_bound * drag_loss
    assert abs(predicted - truth) > 0.0  # the shear does leave an error to bound


def test_a_start_in_the_middle_reproduces_the_tail_of_the_full_run() -> None:
    """Burn to t = 3 s then coast; from a sample during the burn and one after it."""

    def thrust(t: float) -> float:
        return 300.0 if t < 3.0 else 0.0

    def mass_flow(t: float) -> float:
        return 0.5 if t < 3.0 else 0.0

    def fly(y0: np.ndarray, t_grid: np.ndarray, rail: float | None, stop: Any) -> SimulationResult:
        return run_flight(
            FRAME,
            y0,
            t_grid,
            rail_direction=np.tile(rail_direction_ned(85.0, 90.0), (1, 1)),
            rail_length=rail,
            gravity=FlatGravity(),
            thrust=thrust,
            drag=_drag,
            mass_flow_rate=mass_flow,
            burnout_time=3.0,
            air_velocity=_uniform(np.array([2.0, -5.0, 0.0])),
            stop_at=stop,
        )

    grid = np.round(np.arange(0.0, 20.0 + 1e-9, 0.01), 10)
    y_pad = np.zeros((1, 7))
    y_pad[0, 6] = MASS + 1.5
    full = fly(y_pad, grid, 2.0, None)
    for t_start in (1.5, 4.0):
        k = int(round(t_start / 0.01))
        tail = fly(full.trajectory.y[:, k, :], grid[k:], None, "apogee")
        assert tail.trajectory.t[0] == pytest.approx(t_start)
        n = tail.trajectory.t.size
        np.testing.assert_allclose(
            tail.trajectory.y[0], full.trajectory.y[0, k : k + n], rtol=1e-12
        )
        assert n < grid.size - k  # it stopped at the apogee
        t_apogee = float(tail.metrics["apogee_time"])
        assert t_apogee == pytest.approx(full.metrics["apogee_time"], abs=0.011)
        assert tail.trajectory.t[-1] >= t_apogee
        assert tail.metrics["apogee"] == pytest.approx(full.metrics["apogee"], rel=1e-9)


def test_stopping_at_the_apogee_needs_a_climbing_start() -> None:
    falling = np.array([[0.0, 0.0, -500.0, 0.0, 10.0, 5.0, MASS]])
    with pytest.raises(ConfigError, match="apogee"):
        _fly_point(falling)
    with pytest.raises(ConfigError, match="stop_at"):
        run_flight(
            FRAME,
            CLIMB,
            np.linspace(0.0, 1.0, 11),
            rail_direction=UP,
            rail_length=None,
            gravity=FlatGravity(),
            thrust=lambda t: 0.0,
            drag=_drag,
            mass_flow_rate=lambda t: 0.0,
            stop_at="burnout",  # type: ignore[arg-type]
        )


# -- 6DOF to planar, mid-flight -----------------------------------------------------------------

DEMO = Path(__file__).resolve().parent.parent.parent / "data" / "demo_rocket.toml"
HEADWIND_TOWARD_WEST = np.array([0.0, -8.0, 0.0])  # "from 90 degrees" blows toward West
RIGID_BODY = {
    "c_mq": -25.0,
    "c_lp": -0.5,
    "normal_force": "table",
    "normal_force_table": {"mach": [0.0, 3.0], "c_n_alpha": [12.0] * 2, "x_cp": [1.0] * 2},
}


def _scenario(dynamics: str) -> Scenario:
    data: dict[str, Any] = tomllib.loads(DEMO.read_text(encoding="utf-8"))
    data["dynamics"] = dynamics
    data["environment"]["wind"] = {
        "name": "uniform",
        "params": {"speed_m_s": 8.0, "direction_from_deg": 90.0},
    }
    data["rocket"]["rigid_body"] = dict(RIGID_BODY)
    data["motor"]["propellant_inertia"] = {"roll": 0.0004, "pitch": 0.02}
    return Scenario.validate(data)


def test_a_6dof_state_mid_flight_reduces_to_a_planar_run_with_the_same_apogee() -> None:
    from rocket_physics.simulations.flight import run_flight_from_scenario

    registry = ModelRegistry()
    register_builtin_adapters(registry)
    scenario = _scenario("6dof")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        full = run_flight_from_scenario(scenario, registry, flight_duration_s=14.0)
    assert 3.0 < full.metrics["apogee_time"] < 13.0  # the apogee is inside the run, after t = 3 s
    t = full.trajectory.t
    k = int(np.searchsorted(t, 3.0))  # after burnout (2 s), a rail at 85 degrees, a headwind

    models = resolve_scenario_models(scenario, registry)
    rigid = dynamics_from_scenario(scenario, models).rigid  # type: ignore[attr-defined]
    start = reduce(
        full.trajectory.y[0, k], HEADWIND_TOWARD_WEST, t=float(t[k]), frame=full.trajectory.frame
    )
    # No crosswind in this flight, so nothing is dropped.
    assert abs(start.report.crosswind_dropped) < 1e-9
    assert abs(start.report.sideslip_dropped) < 1e-6
    planar = start.dynamics(rigid)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        tail = run_flight(
            full.trajectory.frame,
            start.y0,
            t[k:],
            rail_direction=np.tile(rail_direction_ned(85.0, 90.0), (1, 1)),
            rail_length=None,
            gravity=models.gravity,
            thrust=models.thrust,
            drag=models.drag,
            mass_flow_rate=models.mass_flow_rate,
            air_velocity=start.air_velocity(full.trajectory.frame),
            atmosphere=models.atmosphere,
            thrust_at_altitude=models.thrust_at_altitude,
            drag_in_air=models.body.drag_in_air,
            burnout_time=scenario.motor.burn_time,
            dynamics=planar,
            stop_at="apogee",
        )
    assert tail.metrics["apogee"] == pytest.approx(full.metrics["apogee"], rel=1e-6)
    assert tail.metrics["apogee_time"] == pytest.approx(full.metrics["apogee_time"], abs=0.02)


def test_a_planar_start_exposes_the_point_columns_and_the_dynamics() -> None:
    start = reduce(CLIMB[0])
    assert isinstance(start, PlanarStart)
    assert start.point_state.shape == (1, 7)
    assert start.air_velocity(FRAME) is None
