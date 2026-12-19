"""M1's own closed-form oracle (§5.4.1, RP-008): with `T=0`, `D=0` and constant `g`, the
zero-lift gravity-turn equations reduce *exactly* to classical projectile motion -- the first
test in the project that checks physics, not the code's own output.

Two cases, per the ticket's own text:
- vertical (`theta0 = pi/2`, `d=1`): reduces to vacuum ballistics -- apogee and apogee time have
  closed forms. The vertical case alone cannot tell the `dtheta/dt` equation apart from one
  that is missing entirely (`theta` is not even a stored state at `d=1`).
- a shallower launch (`theta0 < pi/2`, `d=2`): reduces to a parabola -- range, apogee and the
  final flight-path angle all have closed forms, and this is the case that actually exercises
  `dtheta/dt` (verified algebraically in this module's own derivation below: substituting
  `Vx = V*cos(theta)`, `Vy = V*sin(theta)` into the gravity-turn ODEs gives `dVx/dt = 0`,
  `dVy/dt = -g`, i.e. exactly standard projectile motion).
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from tolerances import ANALYTIC

from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.state import point_state

G = 9.80665


def _vacuum_kwargs() -> dict:
    return dict(
        gravity_magnitude=lambda h: np.full_like(np.asarray(h, dtype=float), G),
        thrust=lambda t: 0.0,
        drag=lambda t, h, v: 0.0,
        mass_flow_rate=lambda t: 0.0,
    )


def _dense_grid_including(*special_times: float, t_end: float, n: int = 20_001) -> np.ndarray:
    """A fine background grid over `[0, t_end]`, with `special_times` forced to be exact sample
    points -- so a metric computed by sampling (e.g. `np.max` over altitude) is not limited by
    "did the grid happen to land near the true extremum", and so the trajectory's own last
    sample can be read directly at a known physical instant (e.g. landing)."""
    grid = np.union1d(np.linspace(0.0, t_end, n), np.asarray(special_times, dtype=float))
    return np.sort(grid)


def test_vertical_vacuum_ballistic_matches_the_closed_form_apogee_and_apogee_time() -> None:
    v0 = 100.0
    t_apogee = v0 / G
    expected_apogee = v0**2 / (2 * G)

    layout = point_state(d=1)
    y0 = np.array([[0.0, v0, 1.0]])  # h, V, mass
    t_grid = _dense_grid_including(t_apogee, t_end=t_apogee * 1.5)

    result = run_flight(layout, y0, t_grid, **_vacuum_kwargs())

    assert result.metrics["apogee"] == pytest.approx(expected_apogee, rel=ANALYTIC.rtol)
    assert result.metrics["apogee_time"] == pytest.approx(t_apogee, rel=ANALYTIC.rtol)


def test_parabolic_vacuum_ballistic_matches_the_closed_form_range_apogee_and_final_theta() -> None:
    v0 = 100.0
    theta0 = math.radians(60.0)
    t_apogee = v0 * math.sin(theta0) / G
    t_total = 2.0 * t_apogee  # time to return to h0 = 0
    expected_apogee = (v0 * math.sin(theta0)) ** 2 / (2 * G)
    expected_range = v0**2 * math.sin(2 * theta0) / G
    expected_final_theta = -theta0  # symmetric landing angle (derived in this module's docstring)

    layout = point_state(d=2)
    y0 = np.array([[0.0, 0.0, v0, theta0, 1.0]])  # x, h, V, theta, mass
    t_grid = _dense_grid_including(t_apogee, t_total, t_end=t_total)

    result = run_flight(layout, y0, t_grid, **_vacuum_kwargs())

    assert result.metrics["apogee"] == pytest.approx(expected_apogee, rel=ANALYTIC.rtol)

    final_x = result.trajectory.y[0, -1, layout.slices["x"]][0]
    final_theta = result.trajectory.y[0, -1, layout.slices["theta"]][0]
    assert final_x == pytest.approx(expected_range, rel=ANALYTIC.rtol)
    assert final_theta == pytest.approx(expected_final_theta, rel=ANALYTIC.rtol)


def test_v_to_zero_at_ignition_completes_without_raising_or_nan() -> None:
    # The mandatory guard (§5.4.1): V=0 is exactly the state at ignition, not a corner case.
    layout = point_state(d=2)
    y0 = np.array([[0.0, 0.0, 0.0, math.radians(85.0), 1.0]])  # V=0 at t=0
    t_grid = np.linspace(0.0, 1.0, 1001)

    result = run_flight(layout, y0, t_grid, **_vacuum_kwargs())

    assert np.all(np.isfinite(result.trajectory.y))


def test_v_to_zero_at_a_vertical_apogee_completes_without_raising_or_nan() -> None:
    # Launch straight up: V passes through (near) zero exactly at apogee.
    layout = point_state(d=2)
    v0 = 50.0
    y0 = np.array([[0.0, 0.0, v0, math.pi / 2, 1.0]])
    t_grid = np.linspace(0.0, 2.0 * v0 / G, 2001)

    result = run_flight(layout, y0, t_grid, **_vacuum_kwargs())

    assert np.all(np.isfinite(result.trajectory.y))
