"""Shared by the reaction-wheel tests."""

from __future__ import annotations

import numpy as np

from rocket_physics.models.actuation.reaction_wheel import Wheel


def pyramid(n: int = 4, tilt_deg: float = 35.0) -> list[Wheel]:
    """`n` wheels on a cone around the x axis, spread evenly in azimuth."""
    tilt = np.radians(tilt_deg)
    axes = [
        (np.cos(tilt), np.sin(tilt) * np.cos(a), np.sin(tilt) * np.sin(a))
        for a in 2 * np.pi * np.arange(n) / n
    ]
    return [Wheel(1e-3, 0.1, 500.0, axis=axis) for axis in axes]
