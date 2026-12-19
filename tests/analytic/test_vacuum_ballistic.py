"""The closed-form oracle of the point mass: with `T=0`, `D=0` and constant `g` the equations
reduce *exactly* to classical projectile motion -- a test of the physics, not of the code's own
output.

Two cases:
- vertical: apogee and apogee time have closed forms.
- a shallower launch: range, apogee and the final flight-path angle have closed forms; this is the
  case that tells a correct turning of the velocity from a missing one.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from flight_helpers import G, run_along_rail
from tolerances import ANALYTIC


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

    result = run_along_rail(
        _dense_grid_including(t_apogee, t_end=t_apogee * 1.5), speed0=v0, mass=1.0
    )

    assert result.metrics["apogee"] == pytest.approx(expected_apogee, rel=ANALYTIC.rtol)
    assert result.metrics["apogee_time"] == pytest.approx(t_apogee, rel=ANALYTIC.rtol)


def test_parabolic_vacuum_ballistic_matches_the_closed_form_range_apogee_and_final_angle() -> None:
    v0 = 100.0
    theta0 = math.radians(60.0)
    t_apogee = v0 * math.sin(theta0) / G
    t_total = 2.0 * t_apogee  # time to return to the launch altitude
    expected_apogee = (v0 * math.sin(theta0)) ** 2 / (2 * G)
    expected_range = v0**2 * math.sin(2 * theta0) / G
    expected_final_angle = -theta0  # symmetric landing angle

    result = run_along_rail(
        _dense_grid_including(t_apogee, t_total, t_end=t_total),
        speed0=v0,
        mass=1.0,
        elevation=60.0,
        azimuth=0.0,
    )

    assert result.metrics["apogee"] == pytest.approx(expected_apogee, rel=ANALYTIC.rtol)
    trajectory = result.trajectory
    landing = result.landings[0]
    assert landing is not None
    assert landing.ground_range == pytest.approx(expected_range, rel=ANALYTIC.rtol)
    assert landing.time == pytest.approx(t_total, rel=ANALYTIC.rtol)
    assert landing.speed == pytest.approx(v0, rel=ANALYTIC.rtol)
    # The member rests after touch-down; the sample before it is one grid step short of the
    # landing, where the path angle is still -theta0 to within g*dt/v.
    assert trajectory.flight_path_angle[0, -2] == pytest.approx(expected_final_angle, abs=1e-3)


def test_a_flight_from_rest_at_ignition_completes_without_nan() -> None:
    # Rest is exactly the state at ignition, not a corner case: the rocket axis falls back to the
    # rail direction there.
    result = run_along_rail(np.linspace(0.0, 1.0, 1001), mass=1.0, elevation=85.0)
    assert np.all(np.isfinite(result.trajectory.y))


def test_a_vertical_apogee_completes_without_nan() -> None:
    # Launch straight up: the speed passes through zero exactly at apogee.
    v0 = 50.0
    result = run_along_rail(np.linspace(0.0, 2.0 * v0 / G, 2001), speed0=v0, mass=1.0)
    assert np.all(np.isfinite(result.trajectory.y))
