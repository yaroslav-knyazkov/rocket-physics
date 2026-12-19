"""`LaunchFrame`: the launch site and the transforms between the integrated state and what is
reported (architecture-eci-frames §3, §4). Axes are North, East, Down.

Only the flat Earth is built: the site frame does not move, so the site position and velocity
equal the integrated ones. The methods already take `t` because a rotating Earth will need it.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Literal

import numpy as np

from rocket_physics.errors import ConfigError

#: Below this speed (m/s) a direction is undefined and reported as NaN.
REST_SPEED_EPS = 1e-6

Earth = Literal["flat"]


@dataclass(frozen=True)
class LaunchFrame:
    """`latitude` (deg, geodetic) and `elevation` (m above sea level) of the pad."""

    earth: Earth
    latitude: float
    elevation: float

    def __post_init__(self) -> None:
        if self.earth != "flat":
            raise ConfigError(f"LaunchFrame: only earth='flat' is built, got {self.earth!r}")

    def altitude(self, pos: np.ndarray) -> np.ndarray:
        """Height above sea level of `pos` (..., 3), flat Earth: elevation - Down."""
        return self.elevation - pos[..., 2]

    def position_site(self, t: np.ndarray, pos: np.ndarray) -> np.ndarray:
        del t  # the flat site does not move
        return pos

    def velocity_site(self, t: np.ndarray, pos: np.ndarray, vel: np.ndarray) -> np.ndarray:
        """Velocity relative to the ground."""
        del t, pos  # the flat ground does not move
        return vel

    def to_dict(self) -> dict[str, Any]:
        return {"earth": self.earth, "latitude": self.latitude, "elevation": self.elevation}

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> LaunchFrame:
        return cls(
            earth=data["earth"],
            latitude=float(data["latitude"]),
            elevation=float(data["elevation"]),
        )
