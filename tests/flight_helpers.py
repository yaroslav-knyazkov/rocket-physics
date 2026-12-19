"""Test helper: fly the point mass along a rail of a given elevation, with the plain arguments the
tests think in (altitude, speed along the rail, mass, force callables). Axes are North, East, Down;
the launch site is placed at `h0`, so the vehicle starts on the pad when `rail_length` is given."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np

from rocket_physics.dynamics.frames import rail_direction_ned
from rocket_physics.simulations.flight import run_flight
from rocket_physics.types.frames import LaunchFrame
from rocket_physics.types.results import SimulationResult

G = 9.80665


class FlatGravity:
    """Gravity along Down; `magnitude` is a number or a function of altitude."""

    def __init__(self, magnitude: float | Callable[[np.ndarray], np.ndarray] = G) -> None:
        self._magnitude = magnitude

    def magnitude(self, altitude: np.ndarray) -> np.ndarray:
        altitude = np.asarray(altitude, dtype=float)
        if callable(self._magnitude):
            return np.asarray(self._magnitude(altitude))
        return np.full_like(altitude, self._magnitude)

    def direction(self, position: np.ndarray) -> np.ndarray:
        return np.array([0.0, 0.0, 1.0])


def run_along_rail(
    t_grid: np.ndarray,
    *,
    h0: float = 0.0,
    speed0: float = 0.0,
    mass: float = 5.5,
    elevation: float = 90.0,
    azimuth: float = 0.0,
    n_members: int = 1,
    pos0: tuple[float, float, float] = (0.0, 0.0, 0.0),
    gravity: FlatGravity | None = None,
    thrust: Callable[[float], Any] = lambda t: 0.0,
    drag: Callable[[float, np.ndarray, np.ndarray], Any] = lambda t, h, v: 0.0,
    mass_flow_rate: Callable[[float], Any] = lambda t: 0.0,
    rail_length: float | None = None,
    **kwargs: Any,
) -> SimulationResult:
    """`speed0` is along the rail direction. With `rail_length` the vehicle starts on the rail."""
    direction = rail_direction_ned(elevation, azimuth)
    y0 = np.zeros((n_members, 7))
    y0[:, 0:3] = pos0
    y0[:, 3:6] = speed0 * direction
    y0[:, 6] = mass
    return run_flight(
        LaunchFrame(earth="flat", latitude=39.0, elevation=h0),
        y0,
        t_grid,
        rail_direction=np.tile(direction, (n_members, 1)),
        rail_length=rail_length,
        gravity=gravity or FlatGravity(),
        thrust=thrust,
        drag=drag,
        mass_flow_rate=mass_flow_rate,
        **kwargs,
    )


def climb_rate(result: SimulationResult) -> np.ndarray:
    """Upward velocity (minus the Down component), shape `(N, K)`."""
    return -result.trajectory.y[..., 5]
