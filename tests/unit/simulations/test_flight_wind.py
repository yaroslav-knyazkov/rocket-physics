"""QA additions for the vector point mass: the `air_velocity` seam (constant and height-varying
wind against an independent scipy integration), weathercocking, the rail under wind, the step
index inside the release bisection, seeded per-step random forces, NaN safety at `v_rel = 0`,
thrust while descending, and a mixed pad/airborne ensemble. Axes are North, East, Down.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame

G = 9.80665
FRAME = LaunchFrame(earth="flat", latitude=39.0, elevation=160.0)
K = 0.5 * 1.2 * 0.005 * 0.5  # drag = K v^2
RAIL_L = 8.0
M0 = 6.0


class _Gravity:
    def magnitude(self, altitude: np.ndarray) -> np.ndarray:
        return np.full_like(np.asarray(altitude, dtype=float), G)

    def direction(self, position: np.ndarray) -> np.ndarray:
        return np.array([0.0, 0.0, 1.0])


# Smooth thrust and mass so that the only error against scipy is RK4's own.
def _thrust(t: float) -> np.ndarray:
    return np.asarray(900.0 * math.exp(-t / 1.5))


def _mdot(t: float) -> float:
    return 2.0 * math.exp(-t)


def _mass(t: float) -> float:
    return M0 - 2.0 * (1.0 - math.exp(-t))


def _drag(t, altitude, speed):
    return K * np.asarray(speed) ** 2


def _no_drag(t, altitude, speed):
    return 0.0


def _wind_const(t, pos):
    return np.broadcast_to(np.array([2.0, 8.0, 0.0]), pos.shape).copy()


def _wind_var(t, pos):
    height = FRAME.elevation - pos[..., 2]
    return np.stack(
        [3.0 * height / 1000.0, 6.0 * np.tanh(height / 500.0), np.zeros_like(height)], axis=-1
    )


def _grid(dt: float, t_end: float) -> np.ndarray:
    return np.linspace(0.0, t_end, int(round(t_end / dt)) + 1)


def _y0(n: int = 1, mass: float = M0, pos=(0.0, 0.0, 0.0), vel=(0.0, 0.0, 0.0)) -> np.ndarray:
    return np.tile(np.concatenate([pos, vel, [mass]]), (n, 1))


def _run(t_grid, *, elevation=60.0, azimuth=20.0, y0=None, rail_length=RAIL_L, **kwargs):
    y0 = _y0() if y0 is None else y0
    kwargs.setdefault("thrust", _thrust)
    kwargs.setdefault("drag", _drag)
    kwargs.setdefault("mass_flow_rate", _mdot)
    return run_flight(
        FRAME,
        y0,
        t_grid,
        rail_direction=np.tile(rail_direction_ned(elevation, azimuth), (y0.shape[0], 1)),
        rail_length=rail_length,
        gravity=_Gravity(),
        **kwargs,
    )


def _scipy_reference(wind, t_end, *, elevation=60.0, azimuth=20.0):
    """Cartesian ODEs written from scratch: rail (1 DOF) until s = L, then free flight with the
    thrust along `v_rel`. Returns `(exit speed, state at t_end)`."""
    e = np.array(rail_direction_ned(elevation, azimuth))
    g = np.array([0.0, 0.0, G])

    def force(t, p, v, on_rail):
        v_rel = v - wind(t, p)
        n = np.linalg.norm(v_rel)
        axis = e if on_rail or n <= 1e-9 else v_rel / n  # on the rail the axis is the rail
        drag = -K * n * v_rel
        return float(_thrust(t)) * axis + drag + _mass(t) * g

    def rail(t, u):
        a = e @ force(t, u[0] * e, u[1] * e, True) / _mass(t)
        return [u[1], a]

    hit = lambda t, u: u[0] - RAIL_L  # noqa: E731
    hit.terminal, hit.direction = True, 1
    s1 = solve_ivp(rail, (0, 10), [0.0, 0.0], events=hit, rtol=1e-12, atol=1e-12, method="DOP853")
    t_rel, (_, v_exit) = s1.t_events[0][0], s1.y_events[0][0]

    def free(t, y):
        return np.concatenate([y[3:], force(t, y[:3], y[3:], False) / _mass(t)])

    s2 = solve_ivp(
        free,
        (t_rel, t_end),
        np.concatenate([e * RAIL_L, e * v_exit]),
        rtol=1e-12,
        atol=1e-12,
        method="DOP853",
    )
    return v_exit, s2.y[:, -1]


@pytest.mark.parametrize("wind", [_wind_const, _wind_var], ids=["constant", "height_varying"])
@pytest.mark.parametrize(("elevation", "azimuth"), [(60.0, 20.0), (84.0, 250.0), (90.0, 0.0)])
def test_wind_flight_matches_an_independent_scipy_integration(wind, elevation, azimuth) -> None:
    """Includes a wind with a component along the rail (the rail phase uses only that part)."""
    t_end = 12.0
    v_exit, final = _scipy_reference(wind, t_end, elevation=elevation, azimuth=azimuth)
    result = _run(_grid(0.005, t_end), elevation=elevation, azimuth=azimuth, air_velocity=wind)
    assert result.metrics["rail_exit_speed"] == pytest.approx(v_exit, rel=1e-6)
    np.testing.assert_allclose(result.trajectory.y[0, -1, 0:3], final[0:3], rtol=0, atol=2e-3)
    np.testing.assert_allclose(result.trajectory.y[0, -1, 3:6], final[3:6], rtol=0, atol=2e-3)


def test_a_wind_across_the_rail_does_not_change_the_rail_exit_speed_without_drag() -> None:
    """A vertical rail and an East wind: no force component along the rail changes, so the exit
    speed equals the windless one (with drag the wind would change `|v_rel|`)."""
    calm = _run(_grid(0.01, 3.0), elevation=90.0, drag=_no_drag)
    windy = _run(_grid(0.01, 3.0), elevation=90.0, drag=_no_drag, air_velocity=_wind_const)
    assert windy.metrics["rail_exit_speed"] == pytest.approx(
        calm.metrics["rail_exit_speed"], rel=1e-12
    )


def test_thrust_follows_the_relative_wind_so_the_rocket_turns_into_the_wind() -> None:
    """Vertical rail, steady wind towards East: after the rail `v_rel` has a West component, the
    axis tilts West, and the rocket is pushed West during the burn (no wind: it stays on the
    pad's vertical)."""
    wind = lambda t, pos: np.broadcast_to(np.array([0.0, 10.0, 0.0]), pos.shape).copy()  # noqa: E731
    result = _run(_grid(0.01, 2.0), elevation=90.0, air_velocity=wind)
    calm = _run(_grid(0.01, 2.0), elevation=90.0)
    i = 100
    assert result.trajectory.y[0, i, 1] < -0.1  # moved West (towards the wind's origin)
    assert np.all(calm.trajectory.y[0, :, 0:2] == 0.0)
    assert result.trajectory.aux["axis_azimuth"][0, i] == pytest.approx(-math.pi / 2, abs=1e-6)
    v = result.trajectory.y[0, i, 3:6]
    v_rel = v - np.array([0.0, 10.0, 0.0])
    expected_elevation = math.asin(-v_rel[2] / np.linalg.norm(v_rel))
    assert result.trajectory.aux["axis_elevation"][0, i] == pytest.approx(expected_elevation)
    assert expected_elevation < math.pi / 2


def test_step_index_is_constant_inside_the_release_bisection_too() -> None:
    """Every force call lies in the time span of the step it reports, including the dozens of
    calls of the bisection that finds the release time."""
    t_grid = _grid(0.05, 1.0)
    calls: list[tuple[float, int]] = []

    def record(t, step, pos, vel, mass, air):
        calls.append((t, step))
        return np.zeros((pos.shape[0], 3))

    _run(t_grid, elevation=90.0, extra_forces=(record,))
    assert len(calls) > 4 * (t_grid.size - 1) + 20  # the bisection really ran
    assert all(t_grid[s] - 1e-12 <= t <= t_grid[s + 1] + 1e-12 for t, s in calls)
    steps = [s for _, s in calls]
    assert steps == sorted(steps)
    assert set(steps) == set(range(t_grid.size - 1))


def test_a_per_step_random_force_is_reproducible_with_a_seed_and_held_across_stages() -> None:
    t_grid = _grid(0.01, 3.0)

    def noisy_run(seed: int):
        table = np.random.default_rng(seed).normal(0.0, 0.1, size=(t_grid.size, 1, 1))
        seen: dict[int, np.ndarray] = {}

        def noise(t, step, pos, vel, mass, air):
            seen.setdefault(step, table[step].copy())
            np.testing.assert_array_equal(seen[step], table[step])  # held across all stages
            return table[step] * air.v_rel  # N per m/s: along the axis, as the point mass requires

        return _run(t_grid, extra_forces=(noise,)).trajectory.y

    a, b, c = noisy_run(7), noisy_run(7), noisy_run(8)
    np.testing.assert_array_equal(a, b)
    assert np.abs(a - c).max() > 1e-3


def test_no_nan_and_no_warning_when_the_relative_velocity_vanishes() -> None:
    """Pad at rest, and the exact apogee of a vertical flight (`v = 0`, no wind)."""
    with np.errstate(all="raise"):
        result = _run(_grid(0.01, 40.0), elevation=90.0)
    assert np.isfinite(result.trajectory.y).all()
    assert np.isfinite(result.trajectory.aux["axis_elevation"]).all()
    assert np.isfinite(result.trajectory.speed).all()


def test_thrust_while_descending_pushes_along_the_relative_velocity() -> None:
    """Falling at 50 m/s with thrust on: thrust points down (along `v_rel`) and adds to gravity."""
    thrust = 500.0
    y0 = _y0(mass=7.0, pos=(0.0, 0.0, -1000.0), vel=(0.0, 0.0, 50.0))
    result = _run(
        _grid(1e-3, 2e-3),
        elevation=90.0,
        y0=y0,
        rail_length=None,
        thrust=lambda t: np.asarray(thrust),
        mass_flow_rate=lambda t: 0.0,
    )
    accel = (result.trajectory.y[0, 1, 5] - 50.0) / 1e-3
    assert accel == pytest.approx((thrust - K * 50.0**2) / 7.0 + G, rel=1e-3)
    assert result.trajectory.aux["axis_elevation"][0, 0] == pytest.approx(-math.pi / 2)


def test_a_member_at_the_pad_moving_off_the_rail_is_not_captured() -> None:
    """On the pad but with a velocity that has a component across the rail: free flight."""
    y0 = _y0(mass=5.0, vel=(0.0, 0.0, -5.0))
    kwargs = dict(y0=y0, elevation=60.0, thrust=lambda t: 0.0, mass_flow_rate=lambda t: 0.0)
    with_rail = _run(_grid(0.01, 3.0), **kwargs)
    without_rail = _run(_grid(0.01, 3.0), rail_length=None, **kwargs)
    np.testing.assert_array_equal(with_rail.trajectory.y, without_rail.trajectory.y)


def test_mixed_ensemble_pad_airborne_and_heavy_members_equal_their_single_runs() -> None:
    e = rail_direction_ned(60.0, 20.0)
    y0 = np.vstack(
        [
            _y0(),
            _y0(pos=(5.0, 0.0, -300.0), vel=(0.0, 0.0, -30.0)),  # airborne: not on the rail
            _y0(mass=500.0),  # never leaves
            np.concatenate([[0.0, 0.0, 0.0], 4.0 * e, [M0]])[None, :],  # on the pad, moving
        ]
    )
    t_grid = _grid(0.01, 6.0)
    both = _run(t_grid, y0=y0)
    for member in range(y0.shape[0]):
        single = _run(t_grid, y0=y0[member : member + 1])
        np.testing.assert_array_equal(both.trajectory.y[member], single.trajectory.y[0])
    np.testing.assert_array_equal(both.trajectory.y[2, :, 0:3], 0.0)
