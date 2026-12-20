"""Reaction wheels as an actuator: no force, a moment on the body, and a state of their own.

The state is the absolute angular momentum of each wheel about its axis, `h_i = J_i (Omega_i +
a_i . omega)`, with `A = [a_1 ... a_n]` and the wheel torque `tau` from the motor:

    dh/dt = tau,        Omega = h / J - A' omega
    moment = - A tau - omega x (A h)

The second term is the gyroscopic one: the total momentum `H = I_b omega + A h` obeys
`dH/dt + omega x H = M_ext`. `I_b` is the body inertia *without* the wheel spin inertia
(`body_inertia` turns the CAD value, wheels locked, into it).

The command is the body torque wanted, `(3,)` in rocket axes; the wheels share it (`allocate`).

Implements: eq:actuation:wheel-body
Implements: eq:actuators:wheel-moment
Docs: dev/docs/latex/models/actuation.tex, dev/docs/latex/systems/forces.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.actuators.interface import Loads, VehicleState
from rocket_physics.dynamics.attitude import rotation_matrix
from rocket_physics.models.actuation.reaction_wheel import (
    Wheel,
    allocate,
    axes_matrix,
    max_safe_step,
    motor_torque,
)


class ReactionWheels:
    makes_moment = True

    def __init__(self, wheels: list[Wheel], wheel_speed0: np.ndarray | None = None) -> None:
        self._wheels = wheels
        self._axes = axes_matrix(wheels)
        self._inertia = np.array([w.inertia for w in wheels])
        self._wheel_speed0 = np.zeros(len(wheels)) if wheel_speed0 is None else wheel_speed0
        self._motor_command = np.zeros(len(wheels))
        self.max_step = max_safe_step(wheels)

    def body_inertia(self, inertia: np.ndarray) -> np.ndarray:
        """`I_b = inertia - sum J_i a_i a_i'`: the wheel spin inertia is not counted twice."""
        return inertia - self._axes @ np.diag(self._inertia) @ self._axes.T

    def command(self, t: float, value: np.ndarray) -> None:
        """The body torque wanted from now on, `(3,)` rocket axes; held."""
        self._motor_command = allocate(self._wheels, np.asarray(value, dtype=float))

    def reset(self) -> None:
        """No torque wanted: what a new run starts from. (The wheel speed is state of the run.)"""
        self._motor_command = np.zeros(len(self._wheels))

    def initial_state(self, vehicle: VehicleState) -> np.ndarray:
        assert vehicle.rate is not None
        return self._inertia * (self._wheel_speed0 + self._axes.T @ vehicle.rate)

    def wheel_speed(self, rate: np.ndarray, h: np.ndarray) -> np.ndarray:
        """`Omega = h / J - A' omega`, what a tachometer reads."""
        return h / self._inertia - self._axes.T @ rate

    def wheel_torque(self, rate: np.ndarray, h: np.ndarray) -> np.ndarray:
        return motor_torque(self._wheels, self._motor_command, self.wheel_speed(rate, h))

    def state_rate(self, vehicle: VehicleState, state: np.ndarray) -> np.ndarray:
        assert vehicle.rate is not None
        return self.wheel_torque(vehicle.rate, state)

    def loads(self, vehicle: VehicleState, state: np.ndarray) -> Loads:
        omega = vehicle.rate
        assert omega is not None
        moment = -self._axes @ self.wheel_torque(omega, state) - np.cross(omega, self._axes @ state)
        return Loads(force=np.zeros(3), moment=moment)

    def momentum_ned(
        self, q: np.ndarray, omega: np.ndarray, h: np.ndarray, body_inertia: np.ndarray
    ) -> np.ndarray:
        """`H = I_b omega + A h` in the ground frame; only an external torque changes it."""
        return rotation_matrix(q) @ (body_inertia @ omega + self._axes @ h)
