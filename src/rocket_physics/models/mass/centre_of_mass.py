"""`models/mass/centre_of_mass.py` -- RP-029: `x_m(t)`, the one subsection mass.tex's own
model-coverage audit flagged with no `\\notsim` marker at all (mass.tex §model:mass:cm).

A pure, un-registered L1 helper -- the same seam shape as `aerodynamics/barrowman.py`: no
`MassModel`-shaped adapter class, no `protocols.py` change, not registered in
`models/registry.py`. `x_m(t)` is a diagnostic input (the moment arm the static-margin history
RP-030 builds is measured from), not something any run's state vector consumes.

mass.tex's own equation (§model:mass:cm), casing folded into dry mass the same way
`model:mass:total` already does for `m(t)`:

    x_m(t) = (m_s * x_s + m_prop(t) * x_p(t)) / (m_s + m_prop(t))

`x_p` is held constant in this stage: mass.tex allows a moving `x_p(t)` in principle, but
nothing in the config describes a grain geometry, so `station()` takes a scalar propellant
station rather than inventing a burn-front model -- a moving-station tier is deferred, additive
future work.

`propellant_mass(t)` is the same linear-burn depletion `models/mass/linear_burn.py`'s
`LinearBurnMass.flow_rate` is the derivative of: `m_prop(0) * (1 - t/burn_time)`, clamped to
`[0, m_prop(0)]`. The two adapters are built from the same `Motor` fields but kept separate --
`LinearBurnMass` is the registered-by-direct-construction `MassModel` the RHS consumes
(`simulations/flight.py`), this helper is not.

No `Implements:` label: `mass.tex` has no `\\label{eq:mass:cm}` on this equation yet (only the
section label `\\label{model:mass:cm}`) as of this ticket -- confirmed via
`tests/test_model_docs.py`. Adding that label is a `.tex` edit, out of this ticket's scope.
"""

from __future__ import annotations

import numpy as np
import pydantic


class CentreOfMassConfig(pydantic.BaseModel):
    inert_mass_kg: float = pydantic.Field(gt=0.0)  # m_s = Rocket.dry_mass (casing folded in)
    inert_station_m: float = pydantic.Field(ge=0.0)  # x_s = Rocket.cg_dry, aft of the nose tip
    propellant_mass_kg: float = pydantic.Field(gt=0.0)  # m_prop(0) = Motor.propellant_mass
    propellant_station_m: float = pydantic.Field(ge=0.0)  # x_p = Motor.propellant_station
    burn_time_s: float = pydantic.Field(gt=0.0)  # Motor.burn_time


class CentreOfMass:
    """Stateless. `station(t)` is mass.tex's `x_m(t)` (§model:mass:cm); `propellant_mass(t)`
    is the linear-burn depletion `LinearBurnMass.flow_rate` is the derivative of (negated)."""

    def __init__(self, config: CentreOfMassConfig) -> None:
        self._inert_mass = config.inert_mass_kg
        self._inert_station = config.inert_station_m
        self._propellant_mass_at_ignition = config.propellant_mass_kg
        self._propellant_station = config.propellant_station_m
        self._burn_time = config.burn_time_s

    def propellant_mass(self, t: np.ndarray) -> np.ndarray:
        """`m_prop(t) = m_prop(0) * (1 - t/burn_time)`, clamped to `[0, m_prop(0)]` -- the full
        load before ignition (`t < 0`), zero at and after burnout (`t >= burn_time`)."""
        t_arr = np.asarray(t, dtype=float)
        remaining_fraction = np.clip(1.0 - t_arr / self._burn_time, 0.0, 1.0)
        return self._propellant_mass_at_ignition * remaining_fraction

    def station(self, t: np.ndarray) -> np.ndarray:
        """`x_m(t) = (m_s * x_s + m_prop(t) * x_p) / (m_s + m_prop(t))` -- `x_p` constant (see
        module docstring)."""
        propellant_mass = self.propellant_mass(t)
        numerator = (
            self._inert_mass * self._inert_station + propellant_mass * self._propellant_station
        )
        denominator = self._inert_mass + propellant_mass
        return numerator / denominator
