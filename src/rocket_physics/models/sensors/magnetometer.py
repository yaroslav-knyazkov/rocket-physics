"""A three-axis magnetometer.

    y = (I + S_soft) R^T m_ned + b_hard + b_burn + sigma n

`b_hard` and `S_soft` are the residuals left after the user's calibration, drawn once at turn-on;
`b_burn` is an extra bias while the motor burns. The field comes from the site (no field model).
Implements: eq:sensors:mag
Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.config.avionics import MagnetometerSpec
from rocket_physics.models.sensors.quantities import field_in_body, field_ned, quantise, saturate


class Magnetometer:
    def __init__(self, spec: MagnetometerSpec, rng: np.random.Generator) -> None:
        self.spec = spec
        self._rng = rng
        self.period = 1.0 / spec.sample_rate_hz
        self.saturated = np.zeros(3, dtype=bool)
        self.hard_iron = spec.hard_iron_std * rng.standard_normal(3)
        self.matrix = np.eye(3) + spec.soft_iron_std * rng.standard_normal((3, 3))
        field = spec.field
        self.field_ned = field_ned(field.total_uT, field.inclination_deg, field.declination_deg)

    def measure(self, body_to_ned: np.ndarray, burning: bool = False) -> np.ndarray:
        """One reading (uT, body axes) for a body attitude `body_to_ned`."""
        truth = field_in_body(body_to_ned, self.field_ned)
        spec = self.spec
        if not spec.noise_enabled:
            return truth
        burn = spec.burn_bias if burning else 0.0
        y = (
            self.matrix @ truth
            + self.hard_iron
            + burn
            + spec.noise_std * self._rng.standard_normal(3)
        )
        y = quantise(y, spec.resolution)
        if spec.range is None:
            self.saturated = np.zeros(3, dtype=bool)
            return y
        y, self.saturated = saturate(y, -spec.range, spec.range)
        return y
