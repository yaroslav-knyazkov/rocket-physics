"""`Airbrake`: the brake's speed limit and which drag model it uses (`[airbrake]` in a scenario)."""

from __future__ import annotations

from typing import Literal

import pydantic

from rocket_physics.config._base import ConfigModel
from rocket_physics.config.selection import ModelSelection


class AirbrakeDragSelection(ModelSelection):
    refuses_unknown_keys = True

    family: Literal["airbrake_drag"] = "airbrake_drag"


class Airbrake(ConfigModel):
    refuses_unknown_keys = True

    max_rate: float = pydantic.Field(gt=0.0, allow_inf_nan=False)  # of full travel, per second
    max_extension: float = pydantic.Field(default=1.0, gt=0.0, le=1.0)
    drag: AirbrakeDragSelection
