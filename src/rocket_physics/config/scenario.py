"""`Scenario` (§5.1): the top-level config aggregate — `rocket`, `motor`, `site`,
`environment`, `control`, `dynamics`, `integration`, `seed`, `schema_version`.

`dynamics` uses the **corrected** point/planar/6dof naming (§5.4.1's `State.kind`, `types/
state.py`), not §5.1's own "3DOF | frozen-attitude | 6DOF" wording — that wording predates the
architecture's own M1 correction and does not match the layout kinds RP-003 actually built.
Flagged as a judgment call in the RP-004 report.
"""

from __future__ import annotations

from typing import Any, Literal

import pydantic

from rocket_physics.config._base import ConfigModel
from rocket_physics.config._migration_hints import schema_version_hint
from rocket_physics.config.airbrake import Airbrake
from rocket_physics.config.avionics import AvionicsSpec
from rocket_physics.config.control import ControlSpec
from rocket_physics.config.dispersion import Dispersion
from rocket_physics.config.environment import Environment
from rocket_physics.config.motor import Motor
from rocket_physics.config.recovery import Recovery
from rocket_physics.config.rocket import Rocket
from rocket_physics.config.schema_version import CURRENT_SCHEMA_VERSION
from rocket_physics.config.site import Site


class IntegrationSpec(ConfigModel):
    """Numerics parameters a `Scenario` carries declaratively (§4.2 Seam 2) — `numerics/grid.py`
    and `numerics/rk4.py` (RP-005) are the consumers of these exact names."""

    max_step: float = pydantic.Field(gt=0.0)
    control_sample_rate_hz: float | None = pydantic.Field(default=None, gt=0.0)
    # The longest flight (s); the run stops earlier once every member has landed.
    duration: float = pydantic.Field(default=120.0, gt=0.0, allow_inf_nan=False)
    event_time_tolerance_s: float = pydantic.Field(default=1e-6, gt=0.0)


class Scenario(ConfigModel):
    rocket: Rocket
    motor: Motor
    site: Site
    environment: Environment
    control: ControlSpec
    dynamics: Literal["point", "planar", "6dof"]
    integration: IntegrationSpec
    recovery: Recovery | None = None  # additive: absent means a ballistic flight
    airbrake: Airbrake | None = None  # additive: absent means no brake
    avionics: AvionicsSpec | None = None  # additive: absent means no sensors, no EKF in the flight
    dispersion: Dispersion = Dispersion()  # only a Monte Carlo study reads it
    seed: int = pydantic.Field(ge=0)
    schema_version: int = CURRENT_SCHEMA_VERSION

    @pydantic.field_validator("schema_version")
    @classmethod
    def _schema_version_is_current(cls, value: int) -> int:
        if value != CURRENT_SCHEMA_VERSION:
            raise ValueError(schema_version_hint(value))
        return value

    @pydantic.model_validator(mode="after")
    def _check_control(self) -> Scenario:
        if self.control.law.startswith("airbrake") and self.airbrake is None:
            raise ValueError(f"control law {self.control.law!r} needs an [airbrake] block")
        rate = self.integration.control_sample_rate_hz
        if self.control.controlled and rate not in (None, self.control.sample_rate_hz):
            raise ValueError(
                "integration.control_sample_rate_hz differs from control.sample_rate_hz; "
                "leave it out, the controller's rate sets the grid"
            )
        return self

    @pydantic.model_validator(mode="after")
    def _check_avionics(self) -> Scenario:
        if self.avionics is not None and self.control.controlled:
            raise ValueError(
                "[avionics] and a [control] law cannot both run in one flight yet: use "
                "control.law = 'open-loop' and give your own consumer to the avionics loop"
            )
        return self

    @pydantic.model_validator(mode="after")
    def _check_rigid_body_inputs(self) -> Scenario:
        """Planar and 6dof flight need the rotational inputs; name every one that is missing."""
        if self.dynamics == "point":
            return self
        missing: list[str] = []
        if self.rocket.inertia_dry is None:
            missing.append("rocket.inertia_dry (roll, pitch, yaw)")
        if self.rocket.rigid_body is None:
            missing.append("rocket.rigid_body (c_mq, ...)")
        elif self.dynamics == "6dof" and self.rocket.rigid_body.c_lp is None:
            missing.append("rocket.rigid_body.c_lp")
        if self.motor.propellant_inertia is None and self.motor.grain is None:
            missing.append(
                "exactly one of motor.propellant_inertia (roll, pitch) or motor.grain "
                "(length, outer_diameter, core_diameter)"
            )
        if missing:
            raise ValueError(f"dynamics = {self.dynamics!r} needs: " + "; ".join(missing))
        return self

    @classmethod
    def json_schema(cls) -> dict[str, Any]:
        """For the §6.2 catalogue (`api.list_simulations()` et al., Seam 1, RP-008): a plain
        JSON Schema dict, not a pydantic-specific object."""
        return cls.model_json_schema()
