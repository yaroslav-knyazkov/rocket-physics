"""An actuator that moves to its command at a limited speed (the air brake). The command is held, so
the position is an exact function of time:

    x(t) = x_k + clip(cmd - x_k, -r (t - t_k), +r (t - t_k)),     lower <= x <= upper

Implements: eq:actuation:rate-limit
Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

import numpy as np


class RateLimited:
    def __init__(self, max_rate: float, lower: float = 0.0, upper: float = 1.0) -> None:
        self._max_rate = max_rate
        self._lower = lower
        self._upper = upper

    def position(
        self, start: np.ndarray | float, command: np.ndarray | float, elapsed: np.ndarray | float
    ) -> np.ndarray:
        """Where the actuator is `elapsed` seconds after leaving `start` towards `command`."""
        command = np.clip(command, self._lower, self._upper)
        reach = self._max_rate * np.asarray(elapsed, dtype=float)
        return np.asarray(start + np.clip(command - start, -reach, reach))
