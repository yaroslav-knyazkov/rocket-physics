"""`models/atmosphere/wyoming_sounding.py` -- the experimental data-source tier (§4.2 Seam 3,
architecture-stage3-ned.md §7): a measured balloon-sounding profile, supplied as plain arrays
already in canonical SI units. "Wyoming sounding" names the data's provenance (the University of
Wyoming sounding archive is the standard public source for this kind of profile, atmosphere.tex's
own "Experimental data" paragraph), not a fixed-width page format.

**Pure (L1, §4.1): no file I/O here.** This module takes `height_m`/`pressure_pa`/
`temperature_k`/`mixing_ratio` as already-parsed arrays -- the same shape `TabulatedAeroConfig`
(`models/aerodynamics/tabulated.py`) already uses for table data. Reading the real CSV (its
hPa/Celsius/g-per-kg column units, converted here to Pa/K/kg-per-kg by whichever *loader*
produces this config) is Seam 4's job for the L5 `loaders` package
(`loaders/wyoming_sounding_csv.py`), not this one -- `tests/test_layering.py` enforces that no
L0-L4 module reads a file (bans `pathlib`/`os`/`sys`/network imports outright), so a file-path
config field here would be an architecture violation, not a style choice.

Docs: dev/docs/latex/models/atmosphere.tex, \\S\\ref{model:atmosphere}'s "Experimental data"
paragraph (lines 72-84) for what this tier is and the "linear interpolation in ln p, not in
height" convention it follows, and \\S\\ref{model:atmosphere:thermo} (lines 99-156) for the
virtual-temperature humidity correction this adapter applies for density. No `Implements:` line:
neither paragraph's equation block carries its own `\\label{eq:...}` in the current latex (same
situation as `models/atmosphere/isa.py`), so this docstring cites section/line numbers directly.

**Interpolation.** Within the sounding's own height range, pressure is interpolated log-linearly
in height (`p = exp(lerp(ln p_lo, ln p_hi, t))`, `t` the fractional position between the two
bracketing sample heights) -- this is the concrete place the latex's "ln p, not height" convention
applies, since pressure is the one quantity whose vertical profile is markedly non-linear.
Temperature and mixing ratio are interpolated plain-linearly in height using the same `t`.
**Simplification, documented rather than silently assumed:** the real sample this adapter was
built against has samples ~5-10 m apart, fine enough that linear-in-height and log-p-then-
linear-in-t are visually indistinguishable for T/w over one bracket; a classic coarse ~50-level
sounding page (metres, sometimes kilometres, apart) would need T/w interpolated against the same
ln(p)-based fractional position used for pressure, not a plain height-based `t`, to stay accurate
-- noted here as a forward-compatibility remark, not built now (out of this ticket's scope, same
spirit as the forward-compat remarks elsewhere in this family).

**Fallback outside the sounding's own range.** Above the sounding's own top: falls back to
`Isa` for the *whole* `AtmosphereState` (not a partial blend) -- per the spec's §6.3/6.4
recommendation. The fallback is the full standard atmosphere, but it is not matched to the
sounding: the two differ at the top level by however far the real day is from standard, so the
state jumps there by that difference (a few percent in density).

**Below the sounding's own bottom (user-confirmed decision):** this adapter clamps -- holds the
lowest sample's own `(pressure, temperature, mixing_ratio)` constant for any `altitude <
min(height)`, then runs the SAME humidity-correction/density/speed-of-sound computation on those
held-constant values as the in-range case (no separate code path for density). An earlier version
of this module fell back to `Isa` symmetrically with the above-top case; the user
rejected that after comparing the two at the file's own minimum height (~491 m): the real
sounding gives T ~0.4 C there while ISA at the same altitude gives ~11.8 C -- an ~11.4 K
discontinuity right at the boundary. Clamping avoids that jump, trading off unknown accuracy
below the first sample, which is the lesser problem.
"""

from __future__ import annotations

import numpy as np
import pydantic

from rocket_physics.constants import (
    ISA_DRY_AIR_GAS_CONSTANT_J_KG_K,
    ISA_SPECIFIC_HEAT_RATIO,
)
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.protocols import AtmosphereState


class WyomingSoundingAtmosphereConfig(pydantic.BaseModel):
    """Already-parsed, already-SI sounding levels -- `height_m` (m), `pressure_pa` (Pa),
    `temperature_k` (K), `mixing_ratio` (kg/kg) -- same length, any order (sorted by height on
    construction). A file-based caller builds this via `loaders/wyoming_sounding_csv.py`'s
    reader, which does the hPa->Pa / Celsius->K / (g/kg)->(kg/kg) conversion; this config never
    sees the raw file units."""

    height_m: list[float]
    pressure_pa: list[float]
    temperature_k: list[float]
    mixing_ratio: list[float]

    @pydantic.model_validator(mode="after")
    def _check_equal_lengths(self) -> WyomingSoundingAtmosphereConfig:
        lengths = {
            len(self.height_m),
            len(self.pressure_pa),
            len(self.temperature_k),
            len(self.mixing_ratio),
        }
        if len(lengths) != 1:
            raise ValueError(
                "height_m/pressure_pa/temperature_k/mixing_ratio must all have the same length, "
                f"got {sorted(lengths)}"
            )
        return self


class WyomingSoundingAtmosphere:
    """Stateless after construction (I4-adjacent): the config's arrays are sorted by height once,
    into plain numpy arrays, and never re-read."""

    def __init__(self, config: WyomingSoundingAtmosphereConfig) -> None:
        height = np.asarray(config.height_m, dtype=float)
        order = np.argsort(height)
        self._height = height[order]
        self._pressure_pa = np.asarray(config.pressure_pa, dtype=float)[order]
        self._temperature_k = np.asarray(config.temperature_k, dtype=float)[order]
        self._mixing_ratio = np.asarray(config.mixing_ratio, dtype=float)[order]
        self._isa = Isa(IsaConfig())

    def state(self, altitude: np.ndarray) -> AtmosphereState:
        h = np.asarray(altitude, dtype=float)
        shape = h.shape
        h_flat = h.reshape(-1)

        density = np.empty_like(h_flat)
        pressure = np.empty_like(h_flat)
        temperature = np.empty_like(h_flat)
        speed_of_sound = np.empty_like(h_flat)

        above = h_flat > self._height[-1]
        within_or_below = ~above

        if np.any(above):
            fallback = self._isa.state(h_flat[above])
            density[above] = fallback.density
            pressure[above] = fallback.ambient_pressure
            temperature[above] = fallback.ambient_temperature
            speed_of_sound[above] = fallback.speed_of_sound

        if np.any(within_or_below):
            h_in = h_flat[within_or_below]
            # Clamp anything below the lowest sample up to height[0] exactly (user decision: a
            # discontinuity-free plateau beats an ISA jump at the boundary -- see module
            # docstring). Values already within range pass through unchanged.
            h_in = np.maximum(h_in, self._height[0])
            # side="right" + clip handles the h_in == height[-1] edge exactly (see module
            # docstring's interpolation note / the class's own exact-match unit test). The
            # clamped h_in == height[0] case lands on idx_lo=0, idx_hi=1, t=0 -- exactly the
            # lowest sample's own values, through the same computation path as any other bracket.
            idx_hi = np.searchsorted(self._height, h_in, side="right")
            idx_hi = np.clip(idx_hi, 1, len(self._height) - 1)
            idx_lo = idx_hi - 1

            h_lo, h_hi = self._height[idx_lo], self._height[idx_hi]
            t = (h_in - h_lo) / (h_hi - h_lo)

            p_lo, p_hi = self._pressure_pa[idx_lo], self._pressure_pa[idx_hi]
            p_a = np.exp(np.log(p_lo) + t * (np.log(p_hi) - np.log(p_lo)))

            t_lo, t_hi = self._temperature_k[idx_lo], self._temperature_k[idx_hi]
            t_a = t_lo + t * (t_hi - t_lo)

            w_lo, w_hi = self._mixing_ratio[idx_lo], self._mixing_ratio[idx_hi]
            w = w_lo + t * (w_hi - w_lo)

            t_v = t_a * (1.0 + 0.608 * w)
            rho = p_a / (ISA_DRY_AIR_GAS_CONSTANT_J_KG_K * t_v)
            a = np.sqrt(ISA_SPECIFIC_HEAT_RATIO * ISA_DRY_AIR_GAS_CONSTANT_J_KG_K * t_a)

            density[within_or_below] = rho
            pressure[within_or_below] = p_a
            temperature[within_or_below] = t_a
            speed_of_sound[within_or_below] = a

        return AtmosphereState(
            density=density.reshape(shape),
            ambient_pressure=pressure.reshape(shape),
            ambient_temperature=temperature.reshape(shape),
            speed_of_sound=speed_of_sound.reshape(shape),
        )
