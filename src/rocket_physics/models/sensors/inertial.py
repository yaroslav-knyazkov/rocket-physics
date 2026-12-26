"""An accelerometer or gyro triad with the usual error terms.

Drawn once, at turn-on:   b0 = bias + bias_std n,   T = I + diag(scale_factor_std n) + M,
                          M = off-diagonal terms of size misalignment_std n.
Evolving per reading (period dt):
    b_gm <- e^{-dt/tau} b_gm + gm_std sqrt(1 - e^{-2 dt/tau}) n      (Gauss-Markov, exact step)
    b_rw <- b_rw + K sqrt(dt) n                                      (random walk)
    y = clip(quantise(T x + b0 + b_gm + b_rw + N/sqrt(dt) n), -range, +range)
with N the noise density (plus `noise_density_burn` while the motor burns).

The sensor owns its random stream and draws once per reading, never per integration step.
Implements: eq:sensors:inertial
Implements: eq:sensors:gauss-markov
Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.config.avionics import InertialSensorSpec
from rocket_physics.models.sensors.quantities import quantise, saturate

_OFF_DIAGONAL = ((0, 1), (0, 2), (1, 0), (1, 2), (2, 0), (2, 1))


class InertialSensor:
    def __init__(self, spec: InertialSensorSpec, rng: np.random.Generator) -> None:
        self.spec = spec
        self._rng = rng
        self.period = 1.0 / spec.sample_rate_hz
        self.saturated = np.zeros(3, dtype=bool)  # axes clipped in the last reading

        self.turn_on_bias = spec.bias + spec.bias_std * rng.standard_normal(3)
        self.matrix = np.eye(3) + np.diag(spec.scale_factor_std * rng.standard_normal(3))
        for (row, col), draw in zip(_OFF_DIAGONAL, rng.standard_normal(6), strict=True):
            self.matrix[row, col] += spec.misalignment_std * draw
        # Start the Gauss-Markov bias in its stationary distribution.
        self._gm = spec.gm_std * rng.standard_normal(3) if spec.gm_tau > 0.0 else np.zeros(3)
        self._walk = np.zeros(3)

    def measure(
        self, true_value: np.ndarray, dt: float | None = None, burning: bool = False
    ) -> np.ndarray:
        """One reading of the 3-vector `true_value`, `dt` seconds after the previous one
        (default: the sample period)."""
        x = np.asarray(true_value, dtype=float)
        spec = self.spec
        if not spec.noise_enabled:
            return x.copy()
        dt = self.period if dt is None else dt

        if spec.gm_tau > 0.0:
            decay = np.exp(-dt / spec.gm_tau)
            kick = spec.gm_std * np.sqrt(1.0 - decay**2)
            self._gm = decay * self._gm + kick * self._rng.standard_normal(3)
        self._walk = self._walk + spec.rate_random_walk * np.sqrt(dt) * self._rng.standard_normal(3)
        density = spec.noise_density + (spec.noise_density_burn if burning else 0.0)
        white = density / np.sqrt(dt) * self._rng.standard_normal(3)

        y = self.matrix @ x + self.turn_on_bias + self._gm + self._walk + white
        y = quantise(y, spec.resolution)
        if spec.range is None:
            self.saturated = np.zeros(3, dtype=bool)
            return y
        y, self.saturated = saturate(y, -spec.range, spec.range)
        return y
