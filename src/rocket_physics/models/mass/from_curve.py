"""`models/mass/from_curve.py` -- the thrust-curve-coupled `MassModel` adapter (§4.2 Seam 3):
depletion driven by the actual thrust curve via specific impulse (`thrust.tex`
§model:thrust:depletion, paragraph "Flow from the thrust curve"),

    mdot(t) = T(t) / (g0 * Isp) ,
    m(t) = m0 - (1/(g0*Isp)) * integral_0^t T(tau) dtau ,
    m_b = m0 - I_tot/(g0*Isp) ,     I_tot = integral_0^{t_b} T(t) dt .

The constant-flow-rate model (`linear_burn.py`) is the default of a run; this is the sibling
method cited by the same depletion identity (`eq:mass:prop`). A run selects it with
`motor.propellant_use = "thrust-curve"`.

`flow_rate(t, thrust)` takes the current thrust *value* as a parameter rather than holding its
own `ThrustModel` reference: `MassModel.flow_rate`'s protocol shape (`models/protocols.py`)
already carries `thrust` as an argument for exactly this adapter, so storing a second copy of
"how to get T(t)" inside this class would just duplicate the caller's own thrust evaluation
(the RHS already computes `thrust(t)` once per step for the force balance, §5.4.1) -- the value
is cheap to pass, the model is not cheap to hold twice. `thrust=None` is only the protocol's
default for adapters that do not need it (`LinearBurnMass`); this adapter always needs a real
value and raises `ModelError` rather than silently returning `mdot = 0`/`NaN` when it is
omitted.

Docs: dev/docs/latex/models/thrust.tex (§8.1).

Implements: eq:mass:prop
"""

from __future__ import annotations

import numpy as np
import pydantic

from rocket_physics.constants import STANDARD_GRAVITY_M_S2
from rocket_physics.errors import ModelError


class FromCurveMassConfig(pydantic.BaseModel):
    #: Isp: specific impulse (s), the burn-averaged value a motor data sheet gives
    #: (thrust.tex line 117-121: "published motor data gives only total impulse and propellant
    #: mass, fixing the burn-averaged value").
    specific_impulse_s: float = pydantic.Field(gt=0.0)


class FromCurveMass:
    """Stateless (I4): `flow_rate(t, thrust) = thrust / (g0 * specific_impulse_s)`."""

    def __init__(self, config: FromCurveMassConfig) -> None:
        self._denominator = STANDARD_GRAVITY_M_S2 * config.specific_impulse_s

    def flow_rate(self, t: np.ndarray, thrust: np.ndarray | None = None) -> np.ndarray:
        if thrust is None:
            raise ModelError(
                "FromCurveMass.flow_rate requires `thrust` (T(t), thrust.tex "
                "§model:thrust:depletion) -- mdot is not derivable from `t` alone for this "
                "adapter, unlike LinearBurnMass"
            )
        del t  # mdot depends on T(t), not on t directly, once thrust is supplied
        return np.asarray(thrust, dtype=float) / self._denominator
