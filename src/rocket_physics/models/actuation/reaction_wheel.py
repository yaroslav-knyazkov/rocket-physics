"""Reaction wheel parts: the motor with its limits, and sharing a wanted torque among wheels.

A wheel spins about the unit vector `a_i` fixed in the rocket. `Omega_i` is its speed *relative to
the body* (what a tachometer reads). The torque `tau_i` acts on the wheel along `+a_i`; the body
feels `-tau_i a_i`.

    tau_i = u_i - c_i Omega_i                    motor torque minus viscous friction
    |u_i| <= u_max, and when u_i speeds the wheel up:
    |u_i| <= u_max clip((Omega_max - |Omega_i|) / (0.05 Omega_max), 0, 1)

The motor loses its torque over the last 5% of the speed range. That is continuous, so RK4 does not
chatter at the limit, provided the step is below `inertia 0.05 Omega_max / u_max`.

The speed limit is soft. It only stops the *motor* from adding speed; `Omega_i` is relative to the
body, so a body that turns about the wheel axis can carry the wheel past the limit by up to
`|a_i . d omega|` (QA saw 1.0003 of the limit in a hard turn).

Implements: eq:actuation:wheel-torque
Implements: eq:actuation:allocation
Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rocket_physics.errors import ConfigError

_FADE_FRACTION = 0.05  # the part of the speed range over which the motor torque fades out


@dataclass(frozen=True)
class Wheel:
    inertia: float  # spin inertia J, kg m^2
    max_torque: float  # motor torque limit u_max, N m
    max_speed: float  # speed limit Omega_max relative to the body, rad/s
    friction: float = 0.0  # viscous friction c, N m s
    axis: tuple[float, float, float] = (1.0, 0.0, 0.0)  # in rocket axes; normalised on creation

    def __post_init__(self) -> None:
        if min(self.inertia, self.max_torque, self.max_speed) <= 0.0 or self.friction < 0.0:
            raise ConfigError("a wheel needs positive inertia, torque, speed and friction >= 0")
        axis = np.asarray(self.axis, dtype=float)
        if axis.shape != (3,) or np.linalg.norm(axis) == 0.0:
            raise ConfigError("a wheel axis is a non-zero 3-vector")
        a = axis / np.linalg.norm(axis)
        object.__setattr__(self, "axis", (float(a[0]), float(a[1]), float(a[2])))


def axes_matrix(wheels: list[Wheel]) -> np.ndarray:
    """`A = [a_1 ... a_n]`, `(3, n)`, in rocket axes."""
    return np.array([wheel.axis for wheel in wheels]).T


def max_safe_step(wheels: list[Wheel]) -> float:
    """The longest step that cannot jump across the fade-out of a motor."""
    return min(w.inertia * _FADE_FRACTION * w.max_speed / w.max_torque for w in wheels)


def motor_torque(wheels: list[Wheel], command: np.ndarray, wheel_speed: np.ndarray) -> np.ndarray:
    """The net torque `tau` on each wheel, `(n,)`: the commanded motor torque `u` after the
    torque and speed limits, minus friction."""
    max_torque = np.array([w.max_torque for w in wheels])
    max_speed = np.array([w.max_speed for w in wheels])
    friction = np.array([w.friction for w in wheels])

    u = np.clip(command, -max_torque, max_torque)
    room = np.clip((max_speed - np.abs(wheel_speed)) / (_FADE_FRACTION * max_speed), 0.0, 1.0)
    speeds_up = u * wheel_speed > 0.0
    u = np.where(speeds_up, np.clip(u, -max_torque * room, max_torque * room), u)
    return u - friction * wheel_speed


def allocate(wheels: list[Wheel], body_torque: np.ndarray) -> np.ndarray:
    """Motor commands `u`, `(n,)`, that give the body the torque `M_c`: `-A u = M_c`, so
    `u = -pinv(A) M_c`, the smallest wheel torques that do it. If a wheel would pass its torque
    limit, all are scaled by one factor: the torque gets weaker but keeps its direction. With fewer
    than 3 independent axes the part that cannot be made is dropped."""
    u = -np.linalg.pinv(axes_matrix(wheels)) @ body_torque
    overload = np.max(np.abs(u) / np.array([w.max_torque for w in wheels]))
    return u / overload if overload > 1.0 else u
