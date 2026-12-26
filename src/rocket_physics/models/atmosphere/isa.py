"""`models/atmosphere/isa.py` -- the standard atmosphere (ISA) with all its layers, up to 84.852 km.

Temperature is piecewise linear in height. Pressure follows from it by the hydrostatic balance
and the ideal gas law, density from pressure and temperature (atmosphere.tex, "Standard atmosphere
(ISA)" and "Basic equations"). Layer table: US Standard Atmosphere 1976 (NOAA-S/T 76-1562),
Table 4, the same as ISO 2533:1975 (see the layer table in constants.tex).

Height is **geopotential** height `H`, the standard's own variable. Geometric height `h` is the
radius-based one a state vector holds. They are related by `H = r0 h / (r0 + h)` with
`r0 = 6 356 766 m`. By default the altitude passed in is read as geopotential, as in the report
(the 16 m difference at 10 km is neglected there); this keeps results below 11 km unchanged. For
flights above that, set `altitude_kind="geometric"`: reading a geometric altitude as geopotential
makes the density 0.015 % too low at 3 km, 0.19 % at 10 km and 2.2 % at 30 km.

Above 84.852 km the last temperature is kept (isothermal continuation, pressure decays
exponentially). It is a rough but finite and smooth extension, not a model of the thermosphere.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

import numpy as np
import pydantic

from rocket_physics.constants import (
    ISA_DRY_AIR_GAS_CONSTANT_J_KG_K,
    ISA_SEA_LEVEL_PRESSURE_PA,
    ISA_SEA_LEVEL_TEMPERATURE_K,
    ISA_SPECIFIC_HEAT_RATIO,
    ISA_TROPOSPHERE_LAPSE_RATE_K_M,
    STANDARD_GRAVITY_M_S2,
)
from rocket_physics.models.protocols import AtmosphereState

# Radius of the geopotential-height conversion, USSA-1976 (m).
GEOPOTENTIAL_RADIUS_M = 6356766.0

# USSA-1976 Table 4: base geopotential height (m) and lapse rate (K/m) of each layer. The last
# row is the isothermal continuation above the top of the standard (84.852 km).
_LAYER_BASES: tuple[tuple[float, float], ...] = (
    (0.0, ISA_TROPOSPHERE_LAPSE_RATE_K_M),
    (11000.0, 0.0),
    (20000.0, 0.0010),
    (32000.0, 0.0028),
    (47000.0, 0.0),
    (51000.0, -0.0028),
    (71000.0, -0.0020),
    (84852.0, 0.0),
)

_R = ISA_DRY_AIR_GAS_CONSTANT_J_KG_K
_G0 = STANDARD_GRAVITY_M_S2


@dataclass(frozen=True)
class _Layer:
    base_height_m: float
    lapse_rate_k_m: float
    base_temperature_k: float
    base_pressure_pa: float

    def at(self, height_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Temperature and pressure at geopotential height `height_m`, inside this layer."""
        rise = height_m - self.base_height_m
        if self.lapse_rate_k_m == 0.0:
            temperature = np.full_like(height_m, self.base_temperature_k)
            pressure = self.base_pressure_pa * np.exp(-_G0 * rise / (_R * temperature))
        else:
            temperature = self.base_temperature_k + self.lapse_rate_k_m * rise
            exponent = -_G0 / (self.lapse_rate_k_m * _R)
            pressure = self.base_pressure_pa * (temperature / self.base_temperature_k) ** exponent
        return temperature, pressure


def _build_layers() -> tuple[_Layer, ...]:
    """Each layer starts where the previous one ends, so only sea level is an input."""
    layers: list[_Layer] = []
    temperature, pressure = ISA_SEA_LEVEL_TEMPERATURE_K, ISA_SEA_LEVEL_PRESSURE_PA
    for k, (height, lapse) in enumerate(_LAYER_BASES):
        layer = _Layer(height, lapse, temperature, pressure)
        layers.append(layer)
        if k + 1 < len(_LAYER_BASES):
            t_top, p_top = layer.at(np.array([_LAYER_BASES[k + 1][0]]))
            temperature, pressure = float(t_top[0]), float(p_top[0])
    return tuple(layers)


_LAYERS = _build_layers()
_BASE_HEIGHTS = np.array([layer.base_height_m for layer in _LAYERS])


def geopotential_height(geometric_height_m: np.ndarray) -> np.ndarray:
    """`H = r0 h / (r0 + h)`; `h = +inf` gives the limit `r0`."""
    h = np.asarray(geometric_height_m, dtype=float)
    finite = np.where(np.isposinf(h), 0.0, h)
    height = GEOPOTENTIAL_RADIUS_M * finite / (GEOPOTENTIAL_RADIUS_M + finite)
    return np.where(np.isposinf(h), GEOPOTENTIAL_RADIUS_M, height)


class IsaConfig(pydantic.BaseModel):
    """How to read the altitude passed to `state` (see the module docstring)."""

    altitude_kind: Literal["geopotential", "geometric"] = "geopotential"


class Isa:
    """Stateless (I4): temperature, pressure, density and speed of sound at altitude."""

    def __init__(self, config: IsaConfig) -> None:
        self._geometric = config.altitude_kind == "geometric"

    def state(self, altitude: np.ndarray) -> AtmosphereState:
        height = np.asarray(altitude, dtype=float)
        shape = height.shape
        height = height.reshape(-1)
        if self._geometric:
            height = geopotential_height(height)

        # Heights below sea level stay in layer 0.
        layer_index = np.maximum(np.searchsorted(_BASE_HEIGHTS, height, side="right") - 1, 0)
        first = layer_index[0] if layer_index.size else 0
        if np.all(layer_index == first):  # the usual case (one rocket): no masks to build
            temperature, pressure = _LAYERS[first].at(height)
        else:
            temperature = np.empty_like(height)
            pressure = np.empty_like(height)
            for index in np.unique(layer_index):  # only the layers the heights are in
                in_layer = layer_index == index
                temperature[in_layer], pressure[in_layer] = _LAYERS[index].at(height[in_layer])

        # An unknown altitude gives an unknown state, not the top layer's.
        unknown = np.isnan(height)
        if unknown.any():
            temperature[unknown] = np.nan
            pressure[unknown] = np.nan
        density = pressure / (_R * temperature)
        speed_of_sound = np.sqrt(ISA_SPECIFIC_HEAT_RATIO * _R * temperature)
        return AtmosphereState(
            density=density.reshape(shape),
            ambient_pressure=pressure.reshape(shape),
            ambient_temperature=temperature.reshape(shape),
            speed_of_sound=speed_of_sound.reshape(shape),
        )
