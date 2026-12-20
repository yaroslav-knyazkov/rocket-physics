"""Wind from a table of height, speed and direction. The North and East components are
interpolated linearly in height (not the angle, which jumps at 360 degrees); outside the table the
end values are held.

Docs: dev/docs/latex/models/atmosphere.tex, §model:wind.
Implements: eq:wind:profile
"""

from __future__ import annotations

from typing import Annotated

import numpy as np
import pydantic

from rocket_physics.models.wind.uniform import wind_vector

_FiniteFloat = Annotated[float, pydantic.Field(allow_inf_nan=False)]


class ProfileWindConfig(pydantic.BaseModel):
    model_config = pydantic.ConfigDict(extra="forbid")

    heights_m: list[_FiniteFloat]
    speeds_m_s: list[_FiniteFloat]
    directions_from_deg: list[_FiniteFloat]

    @pydantic.model_validator(mode="after")
    def _a_table_of_equal_lists_with_rising_heights(self) -> ProfileWindConfig:
        n = len(self.heights_m)
        if n == 0 or len(self.speeds_m_s) != n or len(self.directions_from_deg) != n:
            raise ValueError(
                "heights_m, speeds_m_s and directions_from_deg need the same length >= 1"
            )
        if np.any(np.diff(self.heights_m) <= 0.0):
            raise ValueError("heights_m must be strictly increasing")
        if min(self.speeds_m_s) < 0.0:
            raise ValueError("speeds_m_s must not be negative")
        return self


class ProfileWind:
    """Stateless (I4)."""

    def __init__(self, config: ProfileWindConfig) -> None:
        self._heights = np.asarray(config.heights_m, dtype=float)
        self._vectors = np.array(
            [wind_vector(s, d) for s, d in zip(config.speeds_m_s, config.directions_from_deg)]
        )
        self._blowing = [i for i in range(3) if np.any(self._vectors[:, i] != 0.0)]

    def velocity(self, height: np.ndarray, t: np.ndarray) -> np.ndarray:
        """`(..., 3)`, for `height` above ground."""
        del t  # the profile does not change in time
        height = np.asarray(height, dtype=float)
        velocity = np.zeros((*height.shape, 3))
        for i in self._blowing:  # a component that is zero everywhere is not interpolated
            velocity[..., i] = np.interp(height, self._heights, self._vectors[:, i])
        return velocity
