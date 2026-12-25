"""The demo controller: open the brakes just enough to end the climb at a target height.

It finds the opening that, held to the top, ends exactly at the target, so there is no gain to tune.
With `v` the speed up, `k = rho S C_D / (2 m)` the drag per mass and speed squared, the rest of a
vertical coast gains

    gain(v, k) = ln(1 + k v^2 / g) / (2 k)           (v^2 / (2 g) when k -> 0)

so the controller solves `h + gain(v, k) = target` for `k`, turns `k` into a drag coefficient, and
reads the opening that gives it off the drag table. Simplifications: a vertical coast, density and
Mach frozen at their present values, the rate limit of the brake ignored. The drag is therefore
overestimated early and the brakes open a little late; every new sample corrects it. The apogee can
only be lowered, and only as far as fully open brakes allow.

The ignored rate limit has a price (QA, check 6): with a slow brake (`max_rate` 0.5 per second) and
a target that needs most of the brake (1850 m for a free apogee of 2084 m) the apogee ends 7.8 m
high even with no latency. A fast brake does not show it.

`StartAhead` is for a slow computer: the answer arrives `latency` seconds after the estimate it was
computed from, so it is computed from the estimate coasted forward to that time. It helps most
for a gentle target and cannot help when the brake is already fully open. The delay itself matters
only for a target that needs most of the brake: with a rate of 2 per second and 10 Hz, a latency
of 0.5 s costs nothing for a gentle target (1975 m: 0.02 m), but 15.9 m for 1850 m (2.2 m with no
latency), and `StartAhead` brings that to 9.7 m.

Implements: eq:control:coast-gain
Implements: eq:control:coast-time
Implements: eq:control:drag-needed
Docs: dev/docs/latex/control/loop.tex.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, replace

import numpy as np
from scipy.optimize import brentq

from rocket_physics.errors import ConfigError
from rocket_physics.estimation.vertical import VerticalEstimate

_OPENINGS = 21  # openings the drag table is read at
_TEST_MACH = (0.1, 0.5, 0.9, 1.5)  # where the drag is checked to grow with the opening


def coast_gain(v: float, k: float, g: float) -> float:
    """The height a vertical coast gains from speed `v`: `ln(1 + k v^2 / g) / (2 k)`."""
    if k == 0.0:
        return v * v / (2.0 * g)
    return math.log1p(k * v * v / g) / (2.0 * k)


@dataclass(frozen=True)
class CoastModel:
    """What the flight computer knows about the rocket. `drag_coefficient(mach, extension)` is the
    whole rocket's (body plus brake) on `reference_area`."""

    mass: float
    reference_area: float
    gravity: float
    max_extension: float
    density: Callable[[float], float]  # at a height
    speed_of_sound: Callable[[float], float]  # at a height
    drag_coefficient: Callable[[float, float], float]  # (mach, extension)

    def drag_per_mass(self, height: float, speed: float, extension: float) -> float:
        """`k = rho S C_D / (2 m)` with density and Mach frozen at the present values."""
        mach = speed / self.speed_of_sound(height)
        cd = self.drag_coefficient(mach, extension)
        return self.density(height) * self.reference_area * cd / (2.0 * self.mass)


def coast(
    estimate: VerticalEstimate, model: CoastModel, extension: float, duration: float
) -> VerticalEstimate:
    """The estimate `duration` later, coasting straight up with the brake held at `extension`
    (and stopping at the top). `dv/dt = -(g + k v^2)` has the closed form used here."""
    g, h, v = model.gravity, estimate.height, estimate.speed
    k = model.drag_per_mass(h, v, extension)
    if k == 0.0:
        time_to_top = v / g
        v_later = max(v - g * duration, 0.0)
        gain = v * min(duration, time_to_top) - 0.5 * g * min(duration, time_to_top) ** 2
    else:
        rate = math.sqrt(g * k)
        angle = math.atan(v * math.sqrt(k / g)) - duration * rate
        v_later = math.sqrt(g / k) * math.tan(angle) if angle > 0.0 else 0.0
        gain = coast_gain(v, k, g) - coast_gain(v_later, k, g)
    return replace(estimate, time=estimate.time + duration, height=h + gain, speed=v_later)


class TargetApogee:
    """`controller(estimate) -> extension`, 0 closed to `model.max_extension` open."""

    def __init__(self, target_height: float, model: CoastModel) -> None:
        openings = np.linspace(0.0, model.max_extension, _OPENINGS)
        for mach in _TEST_MACH:
            drag = [model.drag_coefficient(mach, float(e)) for e in openings]
            if np.any(np.diff(drag) < 0.0):
                raise ConfigError(
                    "the brake drag must grow with the opening for the target-apogee controller"
                )
        self.target, self.model, self._openings = target_height, model, openings

    def __call__(self, estimate: VerticalEstimate) -> float:
        m, h, v = self.model, estimate.height, estimate.speed
        if h + v * v / (2.0 * m.gravity) <= self.target:
            return 0.0  # even without drag it would not reach the target
        if h >= self.target:
            return m.max_extension
        needed = self.target - h
        k_high = 1e-3
        while coast_gain(v, k_high, m.gravity) > needed:
            k_high *= 2.0
        k = brentq(lambda k: coast_gain(v, k, m.gravity) - needed, 1e-12, k_high, xtol=1e-14)
        cd_wanted = 2.0 * m.mass * k / (m.density(h) * m.reference_area)
        mach = v / m.speed_of_sound(h)
        cds = [m.drag_coefficient(mach, float(e)) for e in self._openings]
        return float(np.interp(cd_wanted, cds, self._openings))


class StartAhead:
    """Wraps any controller: it is given the estimate coasted to `t + latency` with the command
    that is active until then (`active_command()`), so its answer fits the moment it arrives."""

    def __init__(
        self,
        controller: Callable[[VerticalEstimate], float],
        model: CoastModel,
        latency: float,
        active_command: Callable[[], float],
    ) -> None:
        self._controller, self._model = controller, model
        self._latency, self._active_command = latency, active_command

    def __call__(self, estimate: VerticalEstimate) -> float:
        later = coast(estimate, self._model, self._active_command(), self._latency)
        return self._controller(later)
