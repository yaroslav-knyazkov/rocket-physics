"""What the rocket simulation and an actuator say to each other.

    rocket simulation  -- VehicleState -->  actuator          (air brake, wheels, anything else)
    rocket simulation  <-- Loads --------   force + moment

The command changes once per control sample and is held. `loads` is asked at every integration
stage (the force follows the speed inside a step) and must change nothing in the actuator.

`reset` puts the actuator back to what it is at the start of a flight (closed, no command held).
A flight with a control loop and a rotation run call it first, so one actuator object can serve
many flights and each starts the same. Everything that `command` changes must be undone by it.
An actuator that remembers nothing between steps may leave `reset` out (`reset_actuator` skips
it); one that remembers anything (a held command, a clock, a motor setting) must have it, or a
second flight starts from the end of the first.

A command reaches the actuator as the controller gave it: the library's air brake clips it to
its limits, an actuator of your own must do that itself.

An actuator may have a state of its own that the simulation integrates together with the body
(wheel momentum): `initial_state` gives it, `state_rate` its derivative. An actuator without one
returns an empty array.

Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol

import numpy as np


@dataclass(frozen=True)
class VehicleState:
    """Everything an actuator may look at."""

    t: float
    velocity_air: np.ndarray  # velocity through the air, NED, (..., 3)
    mass: np.ndarray
    density: np.ndarray
    mach: np.ndarray
    alpha: np.ndarray
    attitude: np.ndarray | None = None  # q, rocket -> NED; None for the point mass
    rate: np.ndarray | None = None  # omega, rocket axes; None for the point mass


@dataclass(frozen=True)
class Loads:
    force: np.ndarray  # (..., 3), NED
    moment: np.ndarray  # (..., 3), rocket axes, about the centre of mass


class Actuator(Protocol):
    makes_moment: bool  # a point mass cannot turn, so it refuses these
    max_step: float  # the longest integration step the actuator is valid for; inf if none

    def command(self, t: float, value: Any) -> None: ...
    def reset(self) -> None: ...
    def initial_state(self, vehicle: VehicleState) -> np.ndarray: ...
    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray: ...
    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads: ...


def reset_actuator(actuator: Actuator) -> None:
    """Call `actuator.reset()` if it has one: an actuator with no memory need not."""
    reset = getattr(actuator, "reset", None)
    if reset is not None:
        reset()
