"""The air brake as an actuator: the extra drag it adds to the body's own, along the airflow.

    F_brake = - q S_ref dC_D v_hat,        q = 1/2 rho |v|^2

`dC_D(M, alpha, ext)` comes from a drag model (`models/aerodynamics/airbrake.py`). The brake moves
to its commanded extension at a limited rate. Lift and moment of a brake at incidence are zero.

Implements: eq:actuators:brake-force
Docs: dev/docs/latex/models/aerodynamics.tex (section "Air brake drag").
"""

from __future__ import annotations

import numpy as np

from rocket_physics.actuators.interface import Loads, VehicleState
from rocket_physics.control.held import HeldCommand
from rocket_physics.models.actuation.rate_limited import RateLimited
from rocket_physics.models.aerodynamics.airbrake import AirbrakeDrag
from rocket_physics.models.protocols import FlowState


class AirbrakeActuator:
    makes_moment = False
    max_step = np.inf

    def __init__(
        self,
        drag: AirbrakeDrag,
        reference_area: float,
        max_rate: float,
        max_extension: float = 1.0,
    ) -> None:
        self._drag = drag
        self._reference_area = reference_area
        self._extension = HeldCommand(RateLimited(max_rate, 0.0, max_extension))

    def command(self, t: float, value: float) -> None:
        """The extension wanted from time `t` on, 0 closed to 1 open."""
        self._extension.set(t, value)

    def reset(self) -> None:
        """Closed, with no command held: the state a new flight starts from."""
        self._extension.reset()

    def extension(self, t: float) -> float:
        return self._extension.at(t)

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        return np.zeros(0)

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        return np.zeros(0)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        if self.extension(vehicle.t) == 0.0:  # a closed brake adds nothing: skip the drag table
            no_force = np.zeros_like(vehicle.velocity_air)
            return Loads(force=no_force, moment=no_force)
        flow = FlowState(mach=vehicle.mach, angle_of_attack=vehicle.alpha)
        delta_cd = self._drag.increment(flow, np.asarray(self.extension(vehicle.t)))
        velocity = vehicle.velocity_air
        speed = np.linalg.norm(velocity, axis=-1, keepdims=True)
        direction = np.divide(velocity, speed, out=np.zeros_like(velocity), where=speed > 0.0)
        pressure = 0.5 * vehicle.density * speed[..., 0] ** 2
        force = -(pressure * self._reference_area * delta_cd)[..., None] * direction
        return Loads(force=force, moment=np.zeros_like(force))
