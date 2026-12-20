"""Rail friction: `m dV/dt = F.e - mu N sign(V)`, `N` the force pressing the rocket on the rail."""

from __future__ import annotations

import math

import numpy as np
import pytest
from flight_helpers import G, run_along_rail

from rocket_physics.numerics.grid import make_step_grid

MASS = 4.0
GRID = make_step_grid(0.0, 2.0, max_step=0.01)


def _exit_speed(thrust: float, elevation: float, friction: float) -> float:
    result = run_along_rail(
        GRID,
        mass=MASS,
        elevation=elevation,
        rail_length=2.0,
        thrust=lambda t: thrust,
        rail_friction=friction,
    )
    return result.metrics["rail_exit_speed"]


def test_exit_speed_follows_the_energy_balance_with_friction() -> None:
    el, mu, T, L = math.radians(60.0), 0.3, 120.0, 2.0
    expected = math.sqrt(2 * L * (T / MASS - G * math.sin(el) - mu * G * math.cos(el)))
    assert _exit_speed(T, 60.0, mu) == pytest.approx(expected, rel=1e-9)


def test_a_vertical_rail_has_no_friction() -> None:
    assert _exit_speed(120.0, 90.0, 0.5) == pytest.approx(_exit_speed(120.0, 90.0, 0.0), rel=1e-9)


def test_zero_friction_is_the_flight_without_it() -> None:
    kwargs = dict(mass=MASS, elevation=70.0, rail_length=2.0, thrust=lambda t: 120.0)
    plain = run_along_rail(GRID, **kwargs)
    zero = run_along_rail(GRID, rail_friction=0.0, **kwargs)
    assert np.array_equal(plain.trajectory.y, zero.trajectory.y)


def test_thrust_between_the_thresholds_keeps_the_rocket_on_the_pad() -> None:
    """Without friction it would climb (T > m g sin el); friction holds it up to
    m g (sin el + mu cos el)."""
    el, mu = math.radians(45.0), 0.5
    free_limit = MASS * G * math.sin(el)
    held_limit = MASS * G * (math.sin(el) + mu * math.cos(el))
    thrust = 0.5 * (free_limit + held_limit)
    result = run_along_rail(
        GRID,
        mass=MASS,
        elevation=45.0,
        rail_length=2.0,
        thrust=lambda t: thrust,
        rail_friction=mu,
    )
    assert np.all(result.trajectory.y[0, :, 0:6] == 0.0)
    moving = run_along_rail(
        GRID, mass=MASS, elevation=45.0, rail_length=2.0, thrust=lambda t: thrust
    )
    assert moving.trajectory.y[0, -1, 3] != 0.0
