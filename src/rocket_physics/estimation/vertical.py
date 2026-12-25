"""Height, speed and accelerometer bias from an accelerometer and a barometer.

State `x = [h, v, b]`: height above the pad, speed up, accelerometer bias. The accelerometer is the
*input* (so the filter needs no thrust or drag model), the barometer the measurement. With `a` the
upward acceleration the accelerometer reports, over a step `dt`:

    h' = h + v dt + (a - b) dt^2/2        F = [[1, dt, -dt^2/2], [0, 1, -dt], [0, 0, 1]]
    v' = v + (a - b) dt                   G = [dt^2/2, dt, 0]
    b' = b                                Q = sigma_a^2 G G'
    z  = h + noise                        H = [1, 0, 0]

Only valid while the rocket still climbs: after apogee the sign of the vertical part of the
accelerometer reading is wrong.

The filter does not know the tilt of the rocket: whoever feeds it `a` has to assume the axis
elevation. A tilt away from the assumed one is an error in `a`. `acceleration_std` of 0.3 m/s^2
or more covers a small one, but NOT the turn of the axis into the wind: on an 85 degree rail with
wind the speed error was 1.5 m/s rms (3.1 max) against a reported spread of 0.2 m/s (QA, check 4),
and the apogee under control then misses by -4 to -12 m (ideal sensors) or +5 to +14 m (noisy).
Without wind, or on a vertical rail, the error is small. The filter design is unchanged on
purpose: an attitude input is a decision for the user.

Implements: eq:estimation:vertical-model
Docs: dev/docs/latex/control/estimation.tex.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rocket_physics.estimation.kalman import Gaussian, predict, update


@dataclass(frozen=True)
class VerticalEstimate:
    """All the controller sees."""

    time: float
    height: float
    speed: float
    height_std: float
    speed_std: float


class VerticalFilter:
    def __init__(
        self,
        acceleration_std: float,
        bias_std: float,
        height_std: float = 0.1,
        speed_std: float = 0.1,
    ) -> None:
        """The bias starts at 0 with spread `bias_std`; height and speed at 0 (the pad)."""
        self._acceleration_std = acceleration_std
        self.state = Gaussian(np.zeros(3), np.diag([height_std, speed_std, bias_std]) ** 2)

    def predict(self, upward_acceleration: float, dt: float) -> None:
        F = np.array([[1.0, dt, -(dt**2) / 2], [0.0, 1.0, -dt], [0.0, 0.0, 1.0]])
        G = np.array([dt**2 / 2, dt, 0.0])
        Q = self._acceleration_std**2 * np.outer(G, G)
        self.state = predict(self.state, F, Q, known_input=G * upward_acceleration)

    def update_height(self, height: float, height_std: float) -> None:
        H = np.array([[1.0, 0.0, 0.0]])
        self.state = update(self.state, np.array([height]), H, np.array([[height_std**2]]))

    def estimate(self, time: float) -> VerticalEstimate:
        std = np.sqrt(np.diag(self.state.cov))
        h, v, _ = self.state.mean
        return VerticalEstimate(time, float(h), float(v), float(std[0]), float(std[1]))
