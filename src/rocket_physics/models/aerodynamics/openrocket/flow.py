"""`models/aerodynamics/openrocket/flow.py` (RP-020, OpenRocket-aerodynamics stage, §6.2):
`FlowReference` -- the fixed-altitude flow state (`rho`, `a`, `mu`) every drag/lift coefficient
in this stage is evaluated against, plus the two quantities derived from it that every later
module in this stage needs: Reynolds number and the compressibility factor `beta` (the thesis's
own eq (3.13), `openrocket-aero-proposal.md` §1's notation-bridge table).

**Layering (architecture §5.1, Seam 4 / `tools/layers.py`): this module is L1**, same as
`shapes.py` (RP-018). It imports `rocket_physics.errors` (cross-cutting, layer -1) and
`rocket_physics.models.atmosphere.viscosity.dynamic_viscosity`/`rocket_physics.models.protocols
.AtmosphereModel` sideways -- both live under the `models` top-level package (layer 1, same as
this module), so a sideways L1-to-L1 import, never upward.

Two constructors by design (architecture §6.2, "load-bearing for Q8"):

- `from_atmosphere` is the production path: evaluates an `AtmosphereModel` (the ISA tier) at one
  altitude and derives `mu` from its `ambient_temperature` via RP-019's `dynamic_viscosity`.
  Raises `ModelError` if the adapter leaves `ambient_temperature` or `speed_of_sound` `None` --
  i.e. a density-only adapter such as `ConstantAtmosphere` cannot be used here, and this fails
  loudly instead of propagating a `NaN` through every downstream drag/lift coefficient.
- `explicit` is the fixture/oracle path: a MATLAB or `.ork` oracle brings its own atmosphere, so
  `density`/`speed_of_sound`/`dynamic_viscosity` are pinned directly -- no `AtmosphereModel`
  involved. RP-031's cross-check fixture depends on this constructor.

Fixed-`Re` consequence, stated once per the architecture doc so no later ticket re-discovers it:
every drag/lift coefficient this stage builds is a function of Mach **at one altitude** -- not a
function of true (altitude-varying) Reynolds number. §13 of the architecture doc records this as
a known debt, not something this module silently papers over.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rocket_physics.errors import ModelError
from rocket_physics.models.atmosphere.viscosity import dynamic_viscosity
from rocket_physics.models.protocols import AtmosphereModel


@dataclass(frozen=True)
class FlowReference:
    """The fixed-altitude flow state. All four fields are plain scalars (`float`), not arrays --
    one `FlowReference` pins one altitude; `reynolds`/`beta` are what vary over `Ma`."""

    density: float  # rho at the reference altitude
    speed_of_sound: float  # a
    dynamic_viscosity: float  # mu
    # L -- geometry.total_length, the thesis's own Re length scale (the MATLAB reference code's
    # "Lt").
    reference_length: float

    @classmethod
    def from_atmosphere(
        cls,
        atmosphere: AtmosphereModel,
        altitude: float,
        reference_length: float,
    ) -> FlowReference:
        """Evaluate `atmosphere` at one `altitude` and derive `mu` from its own
        `ambient_temperature`. Raises `ModelError` if the adapter leaves `ambient_temperature` or
        `speed_of_sound` unset -- see the module docstring for why this must fail loudly."""
        state = atmosphere.state(np.asarray(altitude, dtype=float))
        if state.ambient_temperature is None or state.speed_of_sound is None:
            raise ModelError(
                "FlowReference.from_atmosphere requires an AtmosphereModel that fills "
                "ambient_temperature and speed_of_sound (e.g. the ISA tier); got an adapter "
                f"({type(atmosphere).__name__}) that left one or both as None."
            )
        mu = dynamic_viscosity(state.ambient_temperature)
        return cls(
            density=float(state.density),
            speed_of_sound=float(state.speed_of_sound),
            dynamic_viscosity=float(mu),
            reference_length=reference_length,
        )

    @classmethod
    def explicit(
        cls,
        *,
        density: float,
        speed_of_sound: float,
        dynamic_viscosity: float,
        reference_length: float,
    ) -> FlowReference:
        """Pin every field directly, with no `AtmosphereModel` involved -- the fixture/oracle
        path (module docstring)."""
        return cls(
            density=density,
            speed_of_sound=speed_of_sound,
            dynamic_viscosity=dynamic_viscosity,
            reference_length=reference_length,
        )

    def reynolds(self, mach: np.ndarray) -> np.ndarray:
        """`Re = rho * (Ma*a) * L / mu`, vectorized over `mach`."""
        mach_a = np.asarray(mach, dtype=float)
        return (
            self.density
            * (mach_a * self.speed_of_sound)
            * self.reference_length
            / (self.dynamic_viscosity)
        )

    def beta(self, mach: np.ndarray) -> np.ndarray:
        """`beta = sqrt(|Ma**2 - 1|)` -- eq (3.13), the compressibility factor used throughout
        this stage's drag/lift build-up. Vectorized over `mach`."""
        mach_a = np.asarray(mach, dtype=float)
        return np.sqrt(np.abs(mach_a**2 - 1.0))
