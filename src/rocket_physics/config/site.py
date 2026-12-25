"""`Site` (§5.1): launch-site geometry. Plain floats only (§5.1's rules: no callables, no numpy
arrays, no file paths — every spec is JSON/TOML-round-trippable)."""

from __future__ import annotations

import pydantic

from rocket_physics.config._base import ConfigModel


class Site(ConfigModel):
    latitude: float = pydantic.Field(ge=-90.0, le=90.0)
    longitude: float = pydantic.Field(ge=-180.0, le=180.0)
    elevation: float
    rail_length: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    rail_azimuth: float = pydantic.Field(ge=0.0, lt=360.0)
    rail_elevation: float = pydantic.Field(ge=0.0, le=90.0)
    rail_friction: float = pydantic.Field(default=0.0, ge=0.0, allow_inf_nan=False)  # mu
