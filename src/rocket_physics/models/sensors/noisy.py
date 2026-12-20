"""A sensor with a fixed bias, white noise and optional quantisation:

    y = x + b + sigma n,    b = bias + bias_std n_0,    n ~ N(0, 1),    then y = r round(y / r)

The bias is drawn once, when the sensor is built; the noise once per *reading*. Each sensor owns a
random stream, so adding one sensor does not change the readings of the others.

Implements: eq:sensors:reading
Docs: dev/docs/latex/models/sensors.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.config.sensors import SensorSpec


def sensor_rng(seed: int, name: str) -> np.random.Generator:
    """The random stream of the sensor called `name`: the same for the same `(seed, name)`."""
    return np.random.default_rng(np.random.SeedSequence([seed, *name.encode()]))


class NoisySensor:
    def __init__(
        self, spec: SensorSpec, rng: np.random.Generator, shape: tuple[int, ...] = ()
    ) -> None:
        self._spec = spec
        self._rng = rng
        self.bias = spec.bias + spec.bias_std * rng.standard_normal(shape)

    def measure(self, true_value: np.ndarray) -> np.ndarray:
        x = np.asarray(true_value, dtype=float)
        y = x + self.bias + self._spec.noise_std * self._rng.standard_normal(x.shape)
        r = self._spec.resolution
        return r * np.round(y / r) if r > 0.0 else y
