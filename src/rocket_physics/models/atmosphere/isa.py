"""`models/atmosphere/isa.py` -- the ISA (International Standard Atmosphere) data-source tier
(§4.2 Seam 3): temperature falls linearly with altitude at a fixed lapse rate, and pressure and
density then *follow* from that temperature profile by the hydrostatic relation and the ideal gas
law, rather than being specified independently (unlike `ConstantAtmosphere`, which states all
three outright).

**Troposphere only.** `atmosphere.tex`'s own ISA paragraph is explicit that the troposphere is
"the one layer this entire sounding-rocket ascent stays within" and "nothing above the
troposphere is used here" -- this adapter implements exactly that one linear-lapse layer (ISA
layer 0, sea level to 11 km), not the full seven-layer USSA-1976/ISO 2533:1975 table. A caller
that evaluates this model above the tropopause gets the troposphere's own linear formula
extrapolated past its valid range (a rough approximation, no layer-switching) -- until the
temperature reaches 0 K near 44 km, where it raises `ModelError` rather than return NaN.

Docs: dev/docs/latex/models/atmosphere.tex, \\S\\ref{model:atmosphere}'s "ISA (International
Standard Atmosphere)" paragraph (lines 44-70) for the formula, and
\\S\\ref{model:atmosphere:thermo} (lines 99-121) for the hydrostatic/ideal-gas derivation it
follows from. No `Implements:` line: the ISA formula's equation block (atmosphere.tex lines
52-58) carries no `\\label{eq:...}` of its own in the current latex to cite (the surrounding
`\\S\\ref` section labels are the only anchors), so this docstring cites the section and line
numbers directly instead, the same way `models/aerodynamics/barrowman.py` does for an equation
block with no label.

Humidity is deliberately out of scope here: ISA is dry-air by definition, and the humidity
correction (atmosphere.tex §model:atmosphere:thermo, the virtual-temperature form) is its own
separate concern layered on top of a data-source tier, not part of the tier itself -- this
adapter never takes a `w` (mixing ratio) argument.

Speed of sound (`a = sqrt(gamma R T_a)`, atmosphere.tex's own "Speed of sound" subsubsection,
right after the thermo section) is temperature-only -- not pressure, not density -- so this
tier supplies it the moment it supplies `T_a`, same `Docs:`/no-`Implements:` citation reasoning
as the main formula above (that equation block carries no `\\label{eq:...}` either).
"""

from __future__ import annotations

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
from rocket_physics.errors import ModelError
from rocket_physics.models.protocols import AtmosphereState


class IsaTroposphereConfig(pydantic.BaseModel):
    """No free parameters: ISA is a defined standard, not something a caller tunes."""


class IsaTroposphere:
    """Stateless (I4): the troposphere-only ISA tier. `T_a(h) = T_0 + L h`;
    `p_a(h) = p_0 (T_a(h)/T_0)^(-g_0/(L R))`; `rho(h) = p_a(h) / (R T_a(h))`
    (atmosphere.tex lines 52-58, ISA paragraph); `a(h) = sqrt(gamma R T_a(h))` (atmosphere.tex's
    "Speed of sound" subsubsection)."""

    def __init__(self, config: IsaTroposphereConfig) -> None:
        del config  # nothing to configure; kept for a uniform adapter constructor signature

    def state(self, altitude: np.ndarray) -> AtmosphereState:
        h = np.asarray(altitude, dtype=float)
        t_a = ISA_SEA_LEVEL_TEMPERATURE_K + ISA_TROPOSPHERE_LAPSE_RATE_K_M * h
        if np.any(t_a <= 0.0):
            # The linear lapse reaches 0 K near 44 km; past it the formulas give NaN/inf, which
            # would flow silently into the drag. Fail loudly instead.
            raise ModelError(
                "IsaTroposphere: altitude is beyond where the linear lapse stays physical "
                "(temperature <= 0 K, ~44 km); the model is valid only up to 11 km"
            )
        exponent = -STANDARD_GRAVITY_M_S2 / (
            ISA_TROPOSPHERE_LAPSE_RATE_K_M * ISA_DRY_AIR_GAS_CONSTANT_J_KG_K
        )
        p_a = ISA_SEA_LEVEL_PRESSURE_PA * (t_a / ISA_SEA_LEVEL_TEMPERATURE_K) ** exponent
        rho = p_a / (ISA_DRY_AIR_GAS_CONSTANT_J_KG_K * t_a)
        speed_of_sound = np.sqrt(ISA_SPECIFIC_HEAT_RATIO * ISA_DRY_AIR_GAS_CONSTANT_J_KG_K * t_a)
        return AtmosphereState(
            density=rho,
            ambient_pressure=p_a,
            ambient_temperature=t_a,
            speed_of_sound=speed_of_sound,
        )
