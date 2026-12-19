"""`Recovery`: the optional scenario block of parachutes (parachute.tex, "Simplified"). A scenario
without it flies ballistically, as before.

Each parachute is a drag coefficient and an area that open all at once: at apogee (after an optional
`delay`, seconds) or at a `height` above the pad on the way down (metres). Drogue and main are two
entries; their drags add.
"""

from __future__ import annotations

from typing import Literal

import pydantic

from rocket_physics.config._base import ConfigModel


class Parachute(ConfigModel):
    drag_coefficient: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    area: float = pydantic.Field(gt=0.0, allow_inf_nan=False)
    open_at: Literal["apogee", "height"] = "apogee"
    delay: float = pydantic.Field(default=0.0, ge=0.0, allow_inf_nan=False)
    height: float | None = pydantic.Field(default=None, gt=0.0, allow_inf_nan=False)

    @pydantic.model_validator(mode="after")
    def _the_trigger_has_what_it_needs(self) -> Parachute:
        if self.open_at == "height" and self.height is None:
            raise ValueError("a parachute with open_at='height' needs `height` (m above the pad)")
        if self.open_at == "height" and self.delay != 0.0:
            raise ValueError("`delay` only applies to open_at='apogee'")
        if self.open_at == "apogee" and self.height is not None:
            raise ValueError("`height` only applies to open_at='height'")
        return self

    @property
    def cd_area(self) -> float:
        """`C_D S` of the canopy (m^2)."""
        return self.drag_coefficient * self.area


class Recovery(ConfigModel):
    parachutes: list[Parachute] = pydantic.Field(min_length=1)
