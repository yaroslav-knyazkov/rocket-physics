"""What the rocket simulation and an actuator say to each other.

    rocket simulation  -- VehicleState -->  actuator          (air brake, wheels, anything else)
    rocket simulation  <-- Loads --------   force + moment

The command changes once per control sample and is held. `loads` is asked at every integration
stage (the force follows the speed inside a step) and must change nothing in the actuator.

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
    def initial_state(self, vehicle: VehicleState) -> np.ndarray: ...
    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray: ...
    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads: ...
