"""`ControlSpec` (§5.1): `law` names what controls the flight, `gains` and `actuator_limits` stay
plain JSON-safe mappings.

    law = "open-loop"                no control
    law = "airbrake-fixed"           the brake is held at gains.extension from burnout (no sensors)
    law = "airbrake-target-apogee"   the brake is opened to end the climb at gains.target_apogee

Two numbers set the clock of the controller and are easy to mix up:

    sample_rate_hz   how often a new computation STARTS
    latency          how long a computation takes: its result reaches the brake this many
                     seconds after it started

A sensor with no block is ideal; `sample_rate_hz` of a sensor defaults to the controller's.
"""

from __future__ import annotations

import pydantic

from rocket_physics.config._base import ConfigModel
from rocket_physics.config.selection import SensorSelection
from rocket_physics.config.sensors import SensorSpec

LAWS = ("open-loop", "airbrake-fixed", "airbrake-target-apogee")
REQUIRED_GAIN = {"airbrake-fixed": "extension", "airbrake-target-apogee": "target_apogee"}


class ControlSpec(ConfigModel):
    law: str
    sample_rate_hz: float = pydantic.Field(gt=0.0)  # computations started per second
    latency: float = pydantic.Field(default=0.0, ge=0.0, allow_inf_nan=False)  # s, start to result
    gains: dict[str, float] = {}
    actuator_limits: dict[str, float] = {}
    sensor: SensorSelection | None = None
    # With a latency, give the controller the estimate coasted forward by it (`StartAhead`).
    start_ahead: bool = False
    barometer: SensorSpec = SensorSpec()
    accelerometer: SensorSpec = SensorSpec()

    @pydantic.model_validator(mode="after")
    def _check_law(self) -> ControlSpec:
        if self.law not in LAWS:
            raise ValueError(f"unknown control law {self.law!r}; known: {list(LAWS)}")
        if self.law == "open-loop":
            return self
        if self.start_ahead and self.law != "airbrake-target-apogee":
            raise ValueError("start_ahead belongs to the law 'airbrake-target-apogee'")
        needed = REQUIRED_GAIN[self.law]
        if needed not in self.gains:
            raise ValueError(f"law {self.law!r} needs gains.{needed}")
        if self.sensor is not None and self.sensor.name != "ideal":
            raise ValueError(
                f"law {self.law!r}: set the sensors in [control.barometer] and "
                "[control.accelerometer], not `sensor`"
            )
        if self.actuator_limits:
            raise ValueError(f"law {self.law!r}: limits belong to [airbrake], not actuator_limits")
        return self

    @property
    def controlled(self) -> bool:
        return self.law != "open-loop"
