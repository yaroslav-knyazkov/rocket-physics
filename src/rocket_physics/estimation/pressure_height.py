"""Height from static pressure, as an altimeter does it: invert the standard atmosphere.

Height above the pad is `isa_height(p) - isa_height(p_pad)`. A barometer bias is in both pressures,
so it cancels to first order.

`height_std` is the spread of that height for a pressure spread; it is zero for a noiseless
barometer, so the loop (`simulations/control_loop.py`) keeps it above a floor.

Implements: eq:sensors:baro-height
Implements: eq:sensors:baro-error
Docs: dev/docs/latex/control/estimation.tex, dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

from functools import cache

import numpy as np

from rocket_physics.constants import ISA_DRY_AIR_GAS_CONSTANT_J_KG_K, STANDARD_GRAVITY_M_S2
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig


@cache
def _table() -> tuple[np.ndarray, np.ndarray]:
    """`-ln p` and the height, every 10 m from -500 m to 40 km. `-ln p` rises with height."""
    heights = np.arange(-500.0, 40_000.0 + 1.0, 10.0)
    pressure = Isa(IsaConfig()).state(heights).ambient_pressure
    assert pressure is not None  # the standard atmosphere always fills it
    return -np.log(pressure), heights


def isa_height(pressure: np.ndarray | float) -> np.ndarray:
    """The standard-atmosphere height of a static pressure (Pa); the end values are held outside
    -500 m to 40 km. Linear in `ln p`, the error is below 1 mm."""
    minus_log_p, heights = _table()
    return np.interp(-np.log(pressure), minus_log_p, heights)


def height_std(pressure: float, pressure_std: float) -> float:
    """What a pressure error costs in metres: `dh = dp R T / (p g)`. It grows with height."""
    temperature = Isa(IsaConfig()).state(isa_height(pressure)).ambient_temperature
    assert temperature is not None
    R, g = ISA_DRY_AIR_GAS_CONSTANT_J_KG_K, STANDARD_GRAVITY_M_S2
    return float(pressure_std * R * temperature / (pressure * g))
