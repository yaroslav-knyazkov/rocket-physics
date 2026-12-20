"""`SensorSpec`: the error model of one sensor, in the unit of what it reads."""

from __future__ import annotations

import pydantic

from rocket_physics.config._base import ConfigModel

_NonNegative = pydantic.Field(default=0.0, ge=0.0, allow_inf_nan=False)


class SensorSpec(ConfigModel):
    refuses_unknown_keys = True

    noise_std: float = _NonNegative  # per reading
    bias: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    bias_std: float = _NonNegative  # spread of the bias drawn when the sensor is built
    resolution: float = _NonNegative  # 0: no quantisation
    sample_rate_hz: float | None = pydantic.Field(default=None, gt=0.0, allow_inf_nan=False)
