"""`models/gravity/inverse_square.py` -- gravity size that weakens with height (gravity.tex,
"Inverse square"), for a flat Earth:

    g(h) = g0 (R_E / (R_E + h))^2 .

It is scaled to the standard value `g0` at sea level, not computed as mu_E / R_E^2 (9.798 m/s^2
at the equator). The standard value is what a scale shows, centrifugal part included, and it
goes with the flat-Earth direction, which is also apparent gravity. Use this size with the
flat-Earth direction only; a radial direction would need mu_E / r^2.

Docs: dev/docs/latex/models/gravity.tex ("Inverse square", no equation label yet)
"""

from __future__ import annotations

import numpy as np
import pydantic

from rocket_physics.constants import EARTH_EQUATORIAL_RADIUS_M, STANDARD_GRAVITY_M_S2


class InverseSquareGravityMagnitudeConfig(pydantic.BaseModel):
    #: g0: size at sea level (m/s^2).
    sea_level_m_s2: float = pydantic.Field(default=STANDARD_GRAVITY_M_S2, gt=0.0)
    #: R_E: Earth's radius (m).
    earth_radius_m: float = pydantic.Field(default=EARTH_EQUATORIAL_RADIUS_M, gt=0.0)


class InverseSquareGravityMagnitude:
    """Stateless (I4). `altitude` is height above sea level."""

    def __init__(self, config: InverseSquareGravityMagnitudeConfig) -> None:
        self._sea_level = config.sea_level_m_s2
        self._radius = config.earth_radius_m

    def magnitude(self, altitude: np.ndarray) -> np.ndarray:
        h = np.asarray(altitude, dtype=float)
        return self._sea_level * (self._radius / (self._radius + h)) ** 2
