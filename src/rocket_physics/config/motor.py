"""`Motor` (§5.1). `ThrustCurveSpec` implements §5.1's own worked example of the "no callables"
rule: a custom thrust curve is `{"kind": "samples", "t": [...], "F": [...]}`, resolved from a
`.eng`/`.rse` file by `loaders/` *before* the config is built — never a
`Callable[[float], float]` field. `"named"` is the other half of the same rule: a registry name
(resolved later, like `config/selection.py`'s `ModelSelection`) rather than an inline lambda.

`propellant_station` (RP-029): the propellant's axial station, aft of the nose tip, feeding
`models/mass/centre_of_mass.py`'s `x_p`. Kept separate from `cg_offset`, whose meaning is
undocumented and intentionally not touched by RP-029."""

from __future__ import annotations

from typing import ClassVar, Literal

import pydantic

from rocket_physics.config._base import ConfigModel


class ThrustCurveSpec(ConfigModel):
    kind: Literal["samples", "named"]
    t: list[float] | None = None
    F: list[float] | None = None
    name: str | None = None
    params: dict[str, float | int | str | bool] = {}

    @pydantic.model_validator(mode="after")
    def _check_shape(self) -> ThrustCurveSpec:
        if self.kind == "samples":
            if self.t is None or self.F is None:
                raise ValueError('thrust_curve kind="samples" requires both t and F')
            if len(self.t) != len(self.F):
                raise ValueError(
                    f"thrust_curve t and F must be the same length "
                    f"(got {len(self.t)} and {len(self.F)})"
                )
        elif self.kind == "named" and self.name is None:
            raise ValueError('thrust_curve kind="named" requires a name')
        return self


class PropellantInertia(ConfigModel):
    """The propellant's moments of inertia at ignition (kg m^2), about its own CG; scaled by
    m_p / m_p0 as it burns."""

    refuses_unknown_keys: ClassVar[bool] = True

    roll: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    pitch: float = pydantic.Field(gt=0.0, allow_inf_nan=False)


class GrainGeometry(ConfigModel):
    """A cylindrical grain with a centre bore (m); its burning inertia is computed from this."""

    refuses_unknown_keys: ClassVar[bool] = True

    length: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    outer_diameter: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    core_diameter: float = pydantic.Field(ge=0.0, allow_inf_nan=False)

    @pydantic.model_validator(mode="after")
    def _check_core_fits(self) -> GrainGeometry:
        if self.core_diameter >= self.outer_diameter:
            raise ValueError(
                f"grain core_diameter={self.core_diameter!r} must be smaller than "
                f"outer_diameter={self.outer_diameter!r}"
            )
        return self


class Misalignment(ConfigModel):
    """Thrust-vector misalignment: a tilt of `angle_deg` towards `azimuth_deg` (measured about
    the body axis) and a lateral offset of the thrust line from the axis (m). All zero means
    a perfectly aligned motor."""

    refuses_unknown_keys: ClassVar[bool] = True

    angle_deg: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    azimuth_deg: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    offset_y: float = pydantic.Field(default=0.0, allow_inf_nan=False)
    offset_z: float = pydantic.Field(default=0.0, allow_inf_nan=False)


class Motor(ConfigModel):
    propellant_mass: float = pydantic.Field(gt=0.0)
    burn_time: float = pydantic.Field(gt=0.0)
    thrust_curve: ThrustCurveSpec
    nozzle_exit_area: float = pydantic.Field(gt=0.0)
    cg_offset: float
    inertia_contribution: float = pydantic.Field(ge=0.0)
    # RP-029: x_p in mass.tex's x_m(t) (§model:mass:cm) -- the propellant's own axial station,
    # aft of the nose tip, same convention as every other station in the project (e.g.
    # FinSet.station, config/geometry.py). Separate from cg_offset above: cg_offset's meaning is
    # undocumented and intentionally not reinterpreted or derived from here (RP-029 D4, option C).
    propellant_station: float = pydantic.Field(ge=0.0)
    # Pressure (Pa) the thrust curve was measured at; if given, the thrust follows the ambient
    # pressure as it climbs (thrust.tex, "Ambient-pressure correction").
    reference_pressure: float | None = pydantic.Field(default=None, gt=0.0, allow_inf_nan=False)
    # "constant-rate": the propellant burns at a steady rate over the burn time;
    # "thrust-curve": it burns in proportion to the thrust.
    propellant_use: Literal["constant-rate", "thrust-curve"] = "constant-rate"
    # Planar/6dof flight needs the propellant's inertia, from exactly one of these two sources;
    # `Scenario` insists on one, this class refuses both.
    propellant_inertia: PropellantInertia | None = None
    grain: GrainGeometry | None = None
    # Nozzle exit, m aft of the nose tip; unset means the rocket's total length.
    nozzle_station: float | None = pydantic.Field(default=None, ge=0.0, allow_inf_nan=False)
    misalignment: Misalignment = Misalignment()

    @pydantic.model_validator(mode="after")
    def _check_one_inertia_source(self) -> Motor:
        if self.propellant_inertia is not None and self.grain is not None:
            raise ValueError(
                "give exactly one of motor.propellant_inertia and motor.grain, not both"
            )
        return self
