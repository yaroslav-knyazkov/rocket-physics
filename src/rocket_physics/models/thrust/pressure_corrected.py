"""`PressureCorrectedThrust` (§4.2 Seam 3): the ambient-pressure correction
(`thrust.tex` §model:thrust:magnitude, "Ambient-pressure correction", line 37-48),

    T(p_a) = T_meas(p_a,0) + A_e * (p_a,0 - p_a) ,

applied only while the motor burns, `0 <= t < burn_time_s` (thrust.tex: "The correction applies
only while the motor burns"); after burnout the thrust is whatever the base gives (zero), so the
correction cannot create thrust out of nothing.

layered over an existing `ThrustModel` rather than built as a standalone curve holder.
`thrust.tex:38`'s own `\\notsim` gave the reason this was not coded as "no simulated run reads
an air state at all" -- now false (ISA/Wyoming adapters supply `ambient_pressure`,
`models/atmosphere/isa.py`/`wyoming_sounding.py`), which is what makes this a self-contained
new adapter rather than a protocol change: `ThrustModel.thrust(t, ambient_pressure)` already
carries the parameter this correction needs (`models/protocols.py`).

Composition, not a standalone adapter: `PressureCorrectedThrust` wraps any `base: ThrustModel`
(a motor data sheet's `ConstantThrust`, or a real curve such as `models/thrust/curve.py`'s
`ThrustCurve`) and reads `T_meas(p_a,0)` from it, the same shape `models/gravity/
composite.py::CompositeGravity` uses to wrap two independently resolved adapters behind one
object. A standalone adapter duplicating the base's own thrust-value/curve storage would
re-implement `ConstantThrust`/`ThrustCurve` a second time for no reason -- this correction is a
single additive term on top of whatever `T_meas` already is, not a new way of producing it.

Docs: dev/docs/latex/models/thrust.tex (§8.1); no `Implements:` line -- the corrected-thrust
equation at line 43-45 carries no `\\label{}` of its own (only the (unrelated) general thrust
definition and the depletion identity in this file are labelled).
"""

from __future__ import annotations

import numpy as np
import pydantic

from rocket_physics.models.protocols import ThrustModel


class PressureCorrectedThrustConfig(pydantic.BaseModel):
    #: p_{a,0}: the pressure the base curve/value was measured at (thrust.tex nomenclature,
    #: "typically sea level").
    reference_pressure_pa: float = pydantic.Field(gt=0.0)
    #: A_e: nozzle exit area (m^2).
    nozzle_exit_area_m2: float = pydantic.Field(gt=0.0)
    #: t_b: the correction acts for 0 <= t < t_b only (no thrust before ignition or after burnout).
    burn_time_s: float = pydantic.Field(gt=0.0)


class PressureCorrectedThrust:
    """Stateless (I4) delegation to the wrapped `base` plus the additive correction term,
    applied only while the motor burns."""

    def __init__(self, base: ThrustModel, config: PressureCorrectedThrustConfig) -> None:
        self._base = base
        self._reference_pressure = config.reference_pressure_pa
        self._nozzle_exit_area = config.nozzle_exit_area_m2
        self._burn_time = config.burn_time_s

    def thrust(self, t: np.ndarray, ambient_pressure: np.ndarray) -> np.ndarray:
        ambient = np.asarray(ambient_pressure, dtype=float)
        reference = np.full_like(ambient, self._reference_pressure)
        measured = np.asarray(self._base.thrust(t, reference))
        correction = self._nozzle_exit_area * (self._reference_pressure - ambient)
        time = np.asarray(t, dtype=float)
        burning = (time >= 0.0) & (time < self._burn_time)
        return measured + np.where(burning, correction, 0.0)
