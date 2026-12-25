"""`simulations/deployment.py` -- L3: which parachutes are open for which member of the ensemble.

A canopy that opens at apogee waits for the apogee of each member and then for its `delay`; one
that opens at a height is triggered by the flight (`simulations/march.py`) when the member passes
that height on the way down. Either way the flight calls `open` at the refined opening time.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from rocket_physics.config.recovery import Parachute


class Deployment:
    def __init__(self, parachutes: Sequence[Parachute], n_members: int) -> None:
        self.parachutes = tuple(parachutes)
        self._cd_areas = np.array([p.cd_area for p in self.parachutes])
        self._opened = np.zeros((len(self.parachutes), n_members), dtype=bool)
        # when each apogee canopy is due, per member; infinite until that member's apogee is seen
        self._due = np.full((len(self.parachutes), n_members), np.inf)

    def cd_area(self, members: slice = slice(None)) -> np.ndarray | None:
        """`C_D S` of the open canopies per member, or None while none is open (so a flight
        without an open canopy takes exactly the ballistic path)."""
        if not self._opened[:, members].any():
            return None
        return self._cd_areas @ self._opened[:, members]

    def apogee_reached(self, member: int, time: float) -> None:
        for p, parachute in enumerate(self.parachutes):
            if parachute.open_at == "apogee":
                self._due[p, member] = time + parachute.delay

    def waiting_for_height(self, p: int) -> np.ndarray:
        """Members whose canopy `p` opens at a height and has not opened yet, `(N,)`."""
        return ~self._opened[p] & (self.parachutes[p].open_at == "height")

    def due(self, p: int, t_lo: float, t_hi: float) -> np.ndarray:
        """Members whose apogee canopy `p` falls due in `[t_lo, t_hi]`, `(N,)`. The window starts
        a little early, so a canopy due in the gap a step leaves at a jump is not lost (an opened
        canopy is not counted again)."""
        return ~self._opened[p] & (self._due[p] >= t_lo - 2e-12) & (self._due[p] <= t_hi)

    def due_time(self, p: int, member: int) -> float:
        return float(self._due[p, member])

    def open(self, p: int, member: int) -> None:
        self._opened[p, member] = True
