"""Model selection: **names-only**, resolved later against the model registry (RP-004, §5.1).

`config/` is L0 and `models/registry.py` is L1 (§4.1) — this module must never import it (that
would be an upward import, banned by Seam 4). Instead, validation against the *real* set of
registered names is **context-driven**: a caller that already has a `ModelRegistry` passes the
known names in via pydantic v2's `context=` at validation time; without a context, any
syntactically valid name is accepted and resolution is deferred ("fails at validation time, not
at run time" is something the *caller* opts into by supplying the context, not something this
type can enforce unconditionally while staying L0).
"""

from __future__ import annotations

import math
from typing import Any, Literal

from pydantic import ValidationInfo, field_validator, model_validator

from rocket_physics.config._base import ConfigModel


class ModelSelection(ConfigModel):
    """Which named adapter a `family` slot (`"atmosphere"`, `"wind"`, ...) uses, plus whatever
    `params` that adapter's own config model will later validate strictly. `params` stays a
    plain JSON-safe mapping here — strict, per-adapter validation happens one layer up, against
    the registry's `ModelInfo.config_model` (§5.1: "no callables, no numpy arrays... every spec
    is JSON/TOML-round-trippable")."""

    family: str
    name: str
    params: dict[str, float | int | str | bool | list[float]] = {}

    @field_validator("params", mode="before")
    @classmethod
    def _list_params_hold_real_finite_numbers(cls, value: Any) -> Any:
        """A list param is a numeric table column: pydantic's lax mode would turn `True` into
        1.0 and `"2"` into 2.0, and NaN/inf cannot survive a JSON round trip, so reject all of
        those up front instead of accepting a table that fails later or silently changes."""
        if not isinstance(value, dict):
            return value
        for key, item in value.items():
            if not isinstance(item, (list, tuple)):
                continue
            for entry in item:
                is_number = isinstance(entry, (int, float)) and not isinstance(entry, bool)
                if not is_number or not math.isfinite(entry):
                    raise ValueError(
                        f"params[{key!r}] must be a list of finite numbers (no booleans, "
                        f"strings, NaN or inf); got {entry!r}"
                    )
        return value

    @model_validator(mode="after")
    def _check_known_name(self, info: ValidationInfo) -> ModelSelection:
        context = info.context or {}
        known_names = context.get("known_names")
        if known_names is None:
            return self
        known_for_family = known_names.get(self.family)
        if known_for_family is not None and self.name not in known_for_family:
            raise ValueError(
                f"unknown {self.family!r} model {self.name!r}; known: {sorted(known_for_family)}"
            )
        return self


class AtmosphereSelection(ModelSelection):
    """`ModelSelection` with `family` fixed to `"atmosphere"` — used by `environment.py`."""

    family: Literal["atmosphere"] = "atmosphere"


class WindSelection(ModelSelection):
    family: Literal["wind"] = "wind"


class GravityMagnitudeSelection(ModelSelection):
    """`ModelSelection` with `family` fixed to `"gravity_magnitude"` -- one half of
    `GravitySelection` (§17, D2 option A)."""

    family: Literal["gravity_magnitude"] = "gravity_magnitude"


class GravityDirectionSelection(ModelSelection):
    """`ModelSelection` with `family` fixed to `"gravity_direction"` -- the other half of
    `GravitySelection` (§17, D2 option A)."""

    family: Literal["gravity_direction"] = "gravity_direction"


class GravitySelection(ConfigModel):
    """Nested composite, **not** a flat `ModelSelection` (§17, D2 — resolved: option A). Gravity
    is selected as two independently-resolved halves, magnitude and direction, composed by the
    caller into one `CompositeGravity` (`models/gravity/composite.py`) rather than registered as
    one combinatorial adapter per (magnitude, direction) pair. `Environment.gravity`'s field
    name/type is unchanged; only this type's own shape changed, from `{family, name, params}` to
    `{magnitude, direction}`."""

    magnitude: GravityMagnitudeSelection
    direction: GravityDirectionSelection


class AeroSelection(ModelSelection):
    """Used by `rocket.py`'s `aero` field. Family name matches `models/aerodynamics/`
    (§7), not the shorter "aero" some architecture prose uses informally."""

    family: Literal["aerodynamics"] = "aerodynamics"


class SensorSelection(ModelSelection):
    family: Literal["sensors"] = "sensors"
