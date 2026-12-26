"""A barometer: pressure with a port error, a first-order lag, bias, random walk, noise.

    p_port = p + C_p(Ma) q
    p_lag <- p_lag + (1 - e^{-dt/tau}) (p_port - p_lag)           (tau = 0: no lag)
    y = clip(quantise(p_lag + bias + b_rw + sigma n))

`p` comes from the atmosphere (ISA by default, via `measure_at_altitude`).
Implements: eq:sensors:baro
Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.config.avionics import BarometerSpec
from rocket_physics.models.atmosphere.isa import Isa, IsaConfig
from rocket_physics.models.sensors.quantities import quantise, saturate


class Barometer:
    def __init__(
        self, spec: BarometerSpec, rng: np.random.Generator, atmosphere: object | None = None
    ) -> None:
        self.spec = spec
        self._rng = rng
        self._atmosphere = atmosphere if atmosphere is not None else Isa(IsaConfig())
        self.period = 1.0 / spec.sample_rate_hz
        self.saturated = False
        self.turn_on_bias = spec.bias + spec.bias_std * rng.standard_normal()
        self._walk = 0.0
        self._lagged: float | None = None

    def measure(
        self,
        pressure: float,
        dynamic_pressure: float = 0.0,
        mach: float = 0.0,
        dt: float | None = None,
    ) -> float:
        """One reading of the ambient `pressure` (Pa)."""
        spec = self.spec
        if not spec.noise_enabled:
            return float(pressure)
        dt = self.period if dt is None else dt

        port = pressure
        if spec.port_error is not None:
            port += float(np.interp(mach, spec.port_error.mach, spec.port_error.c_p)) * (
                dynamic_pressure
            )
        if spec.lag > 0.0 and self._lagged is not None:
            self._lagged += (1.0 - np.exp(-dt / spec.lag)) * (port - self._lagged)
        else:
            self._lagged = port
        self._walk += spec.random_walk * np.sqrt(dt) * self._rng.standard_normal()

        y = (
            self._lagged
            + self.turn_on_bias
            + self._walk
            + spec.noise_std * self._rng.standard_normal()
        )
        y, clipped = saturate(
            quantise(np.asarray(y), spec.resolution), spec.range_min, spec.range_max
        )
        self.saturated = bool(clipped)
        return float(y)

    def measure_at_altitude(
        self,
        altitude: float,
        dynamic_pressure: float = 0.0,
        mach: float = 0.0,
        dt: float | None = None,
    ) -> float:
        """One reading at `altitude`, the true pressure taken from the atmosphere."""
        pressure = float(self._atmosphere.state(np.asarray(altitude)).ambient_pressure)  # type: ignore[attr-defined]
        return self.measure(pressure, dynamic_pressure, mach, dt)
