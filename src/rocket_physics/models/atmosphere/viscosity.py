"""Dynamic viscosity of air as a pure function of ambient temperature, by Sutherland's law.

Placement is deliberate: `AtmosphereState` already carries `ambient_temperature`
(`models/protocols.py`), and viscosity is a pure function of that one field alone -- so this is a
plain module-level function rather than a new `AtmosphereState` field or a new protocol method.
Adding either would touch `protocols.py`, which this stage is designed to avoid touching.

Docs: dev/docs/latex/models/atmosphere.tex, §model:atmosphere:viscosity ("Viscosity" subsection,
the unlabeled equation block right after it). No `Implements:` line: that equation block carries
no `\\label{eq:...}` of its own in the current latex to cite (only the surrounding `\\S\\ref`
section label exists), the same reasoning `models/atmosphere/isa.py` documents for its own
unlabeled equation blocks. RP-032 is expected to add the missing label; once it does, this
docstring should gain a formal back-reference to it (see the project's `Implements:` convention,
§8.3 of the architecture doc).

The formula itself (atmosphere.tex's own form, not re-derived here):
`mu(T) = mu_ref * (T/T_ref)^(3/2) * (T_ref + S)/(T + S)`, with `mu_ref`, `T_ref` and `S` the
Sutherland-law constants for air (`rocket_physics.constants`).
"""

from __future__ import annotations

import numpy as np

from rocket_physics.constants import (
    SUTHERLAND_CONSTANT_K,
    SUTHERLAND_REFERENCE_TEMPERATURE_K,
    SUTHERLAND_REFERENCE_VISCOSITY_PA_S,
)


def dynamic_viscosity(temperature: np.ndarray) -> np.ndarray:
    """mu(T) = mu_ref * (T/T_ref)**1.5 * (T_ref + S) / (T + S), Sutherland's law
    (atmosphere.tex §model:atmosphere:viscosity)."""
    t_a = np.asarray(temperature, dtype=float)
    return (
        SUTHERLAND_REFERENCE_VISCOSITY_PA_S
        * (t_a / SUTHERLAND_REFERENCE_TEMPERATURE_K) ** 1.5
        * (SUTHERLAND_REFERENCE_TEMPERATURE_K + SUTHERLAND_CONSTANT_K)
        / (t_a + SUTHERLAND_CONSTANT_K)
    )
