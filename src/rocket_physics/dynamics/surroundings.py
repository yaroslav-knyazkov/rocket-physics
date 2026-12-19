"""`dynamics/surroundings.py` -- L2: what the rocket is flying through, at a position
(architecture-eci-frames §6.1). The only place where gravity, the motion of the air and altitude
are decided; the forces see only the results.

Flat Earth: gravity is the model's magnitude along Down, and the air is at rest unless an
`air_velocity` callable says otherwise. Wind, and later Earth rotation, enter through
`air_velocity` and nowhere else.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from rocket_physics.types.frames import LaunchFrame

#: `air_velocity(t, pos) -> (N, 3)`: velocity of the air at `pos` (N, 3), in the integration axes.
#: `t` is a float, or an array of `pos.shape[:-1]` when many instants are asked at once.
AirVelocity = Callable[[float | np.ndarray, np.ndarray], np.ndarray]


class Gravity(Protocol):
    def magnitude(self, altitude: np.ndarray) -> np.ndarray: ...

    def direction(self, position: np.ndarray) -> np.ndarray: ...


@dataclass(frozen=True)
class Conditions:
    """`g` and `v_air` are `(N, 3)`, `altitude` is `(N,)`."""

    g: np.ndarray
    v_air: np.ndarray
    altitude: np.ndarray


class Surroundings:
    def __init__(
        self, frame: LaunchFrame, gravity: Gravity, air_velocity: AirVelocity | None = None
    ) -> None:
        self._frame = frame
        self._gravity = gravity
        self._air_velocity = air_velocity

    def altitude(self, pos: np.ndarray) -> np.ndarray:
        """Height above sea level of `pos` (N, 3)."""
        return self._frame.altitude(pos)

    def at(self, t: float | np.ndarray, pos: np.ndarray) -> Conditions:
        altitude = self._frame.altitude(pos)
        g = self._gravity.magnitude(altitude)[..., np.newaxis] * self._gravity.direction(pos)
        v_air = np.zeros_like(pos) if self._air_velocity is None else self._air_velocity(t, pos)
        return Conditions(g=g, v_air=v_air, altitude=altitude)
