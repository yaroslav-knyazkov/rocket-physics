"""A command held between samples, acted on by an actuator. It is the only mutable piece: the
position is a known function of time, not an integrated state, so any time inside an integration
step may be asked for.
"""

from __future__ import annotations

from rocket_physics.models.protocols import ActuationModel


class HeldCommand:
    def __init__(self, actuator: ActuationModel, start: float = 0.0) -> None:
        self._actuator = actuator
        self._start_time = 0.0
        self._start_position = start
        self._command = start

    def set(self, t: float, command: float) -> None:
        """A new command from time `t`; the motion starts where the actuator is now, so the
        position stays continuous."""
        self._start_position = self.at(t)
        self._start_time = t
        self._command = command

    def at(self, t: float) -> float:
        return float(
            self._actuator.position(self._start_position, self._command, t - self._start_time)
        )
