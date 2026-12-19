"""A member stops at the ground: it is located by bisection, then rests at the landing point, and
the run ends once every member has landed. Axes are North, East, Down; up is negative Down.
"""

from __future__ import annotations

import numpy as np
import pytest
from flight_helpers import FlatGravity, G, run_along_rail
from scipy.integrate import solve_ivp

from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.trajectory import EventLog

DT = 0.01


def _grid(t_end: float, dt: float = DT) -> np.ndarray:
    return np.linspace(0.0, t_end, int(round(t_end / dt)) + 1)


def _throw(speeds: list[float], t_end: float = 14.0, **kwargs):
    """Vertical throws in vacuum from the pad, one member per speed (m/s, up)."""
    y0 = np.zeros((len(speeds), 7))
    y0[:, 5] = -np.asarray(speeds)
    y0[:, 6] = 5.0
    return run_flight(
        LaunchFrame(earth="flat", latitude=39.0, elevation=100.0),
        y0,
        _grid(t_end),
        rail_direction=np.tile(rail_direction_ned(90.0, 0.0), (len(speeds), 1)),
        rail_length=None,
        gravity=FlatGravity(),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0,
        mass_flow_rate=lambda t: 0.0,
        **kwargs,
    )


def _kinds(result, kind: str, member: int = 0) -> list[float]:
    return [e.time for e in result.events.events if e.kind == kind and e.index == member]


def test_the_impact_time_and_speed_are_exact_for_a_parabola() -> None:
    result = _throw([20.0])
    landing = result.landings[0]
    assert landing is not None
    assert landing.time == pytest.approx(2 * 20.0 / G, abs=1e-9)
    assert landing.speed == pytest.approx(20.0, abs=1e-9)  # not the rest state after impact
    assert landing.ground_range == pytest.approx(0.0, abs=1e-12)


def test_the_member_rests_at_the_landing_point_and_never_goes_below_ground() -> None:
    result = _throw([20.0, 60.0])
    traj = result.trajectory
    after = traj.t > result.landings[0].time
    assert after.any()
    assert np.all(traj.altitude[0, after] == 100.0)  # exactly on the ground
    assert np.all(traj.y[0, after, 3:6] == 0.0)  # at rest
    assert np.all(traj.altitude[0] >= 100.0)
    assert np.all(traj.altitude[1] >= 100.0)


def test_the_run_ends_one_step_after_the_last_member_lands() -> None:
    result = _throw([20.0], t_end=60.0)
    t_land = result.landings[0].time
    assert result.trajectory.t[-1] == pytest.approx(t_land, abs=DT)
    assert result.trajectory.t[-1] >= t_land


def test_a_late_member_keeps_flying_and_the_early_one_stays_put() -> None:
    mixed = _throw([20.0, 60.0])
    alone = _throw([60.0])
    # The ensemble runs on until the slower member lands; the early one does not move.
    assert mixed.trajectory.t[-1] == pytest.approx(mixed.landings[1].time, abs=DT)
    early_xyz = mixed.trajectory.y[0, mixed.trajectory.t > mixed.landings[0].time, 0:3]
    assert np.all(early_xyz == early_xyz[0])
    # And the flying member is untouched by it.
    k = alone.trajectory.t.shape[0]
    np.testing.assert_array_equal(mixed.trajectory.y[1, :k], alone.trajectory.y[0])
    assert mixed.landings[1] == alone.landings[0]


def test_a_member_that_has_not_landed_has_no_landing_and_the_run_goes_to_the_end() -> None:
    result = _throw([20.0, 60.0], t_end=5.0)
    assert result.landings[0] is None or result.landings[0].time <= 5.0
    assert result.landings[1] is None
    assert result.trajectory.t[-1] == 5.0


def test_a_rocket_held_on_the_rail_at_the_start_is_not_landed() -> None:
    # Thrust below weight: held down at the pad, height above ground stays 0 for the whole run.
    result = run_along_rail(_grid(3.0), mass=5.0, rail_length=3.0, thrust=lambda t: 10.0, h0=100.0)
    assert result.landings == (None,)
    assert not [e for e in result.events.events if e.kind == "ground_impact"]
    assert result.trajectory.t[-1] == 3.0


def test_events_of_the_flight_are_recorded_with_refined_times() -> None:
    result = _throw([20.0])
    assert _kinds(result, "apogee") == [pytest.approx(20.0 / G, abs=1e-9)]
    assert _kinds(result, "ground_impact") == [pytest.approx(2 * 20.0 / G, abs=1e-9)]
    assert isinstance(result.events, EventLog)
    times = [e.time for e in result.events.events]
    assert times == sorted(times)


def test_rail_exit_is_an_event() -> None:
    result = run_along_rail(_grid(2.0), mass=5.0, rail_length=2.0, thrust=lambda t: 200.0, h0=100.0)
    (t_exit,) = _kinds(result, "rail_exit")
    # s = (F/m - g) t^2 / 2 = 2 m
    assert t_exit == pytest.approx(np.sqrt(2 * 2.0 / (200.0 / 5.0 - G)), abs=1e-9)


def test_burnout_is_recorded_when_the_burn_time_is_given() -> None:
    result = _throw([20.0], burnout_time=0.5)
    assert _kinds(result, "burnout") == [0.5]


def test_the_impact_with_drag_matches_an_independent_solve_ivp() -> None:
    k = 0.5 * 1.2 * 0.02 * 0.5  # 1/2 rho S Cd
    mass = 5.0

    def drag(t, h, v):
        return k * np.asarray(v) ** 2

    result = run_along_rail(_grid(60.0), mass=mass, h0=100.0, speed0=80.0, drag=drag)

    def rhs(t, s):
        return [s[1], -G - np.sign(s[1]) * k * s[1] ** 2 / mass]  # s: height, velocity up

    ground = lambda t, s: s[0] if t > 1.0 else 1.0  # noqa: E731
    ground.terminal, ground.direction = True, -1
    ref = solve_ivp(rhs, (0, 60), [0.0, 80.0], events=ground, rtol=1e-12, atol=1e-12)
    landing = result.landings[0]
    assert landing is not None
    assert landing.time == pytest.approx(ref.t_events[0][0], abs=1e-6)
    assert landing.speed == pytest.approx(-ref.y_events[0][0][1], abs=1e-5)
