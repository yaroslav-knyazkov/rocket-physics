"""Constant wind: the same vector at every height and time.

Docs: dev/docs/latex/models/atmosphere.tex, §model:wind.
Implements: eq:wind:from-direction
Implements: eq:wind:constant
"""

from __future__ import annotations

import math

import numpy as np
import pydantic


def wind_vector(speed: float, direction_from_deg: float) -> np.ndarray:
    """`(North, East, Down)` velocity of air that blows FROM `direction_from_deg` (clockwise from
    North): the air moves the opposite way, so the signs are minus."""
    angle = math.radians(direction_from_deg)
    return np.array([-speed * math.cos(angle), -speed * math.sin(angle), 0.0])


class UniformWindConfig(pydantic.BaseModel):
    model_config = pydantic.ConfigDict(extra="forbid")

    speed_m_s: float = pydantic.Field(ge=0.0, allow_inf_nan=False)
    direction_from_deg: float = pydantic.Field(allow_inf_nan=False)


class UniformWind:
    """Stateless (I4)."""

    def __init__(self, config: UniformWindConfig) -> None:
        self._vector = wind_vector(config.speed_m_s, config.direction_from_deg)

    def velocity(self, height: np.ndarray, t: np.ndarray) -> np.ndarray:
        """`(..., 3)`, for `height` above ground."""
        shape = np.broadcast_shapes(np.shape(height), np.shape(t))
        return np.broadcast_to(self._vector, (*shape, 3)).copy()
