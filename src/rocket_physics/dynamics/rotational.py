"""Rotation of a rigid body under a moment (pure equations, rocket axes).

    I domega/dt = M - omega x (I omega)          dq/dt = 1/2 q (x) (0, omega)

`M` is every moment on the body about its centre of mass: external ones and those of actuators.
The body does not know what made them. With reaction wheels `M` includes the wheel moment and `I`
is the body inertia without the wheels' spin inertia (`eq:actuation:wheel-body`).

Implements: eq:actuation:wheel-body
Docs: dev/docs/latex/models/actuation.tex.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.dynamics.attitude import quaternion_rate
from rocket_physics.dynamics.axis import cross


def rigid_body_rates(
    q: np.ndarray, omega: np.ndarray, moment: np.ndarray, inertia: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """`(dq/dt, domega/dt)`: `q` the scalar-first attitude, `omega` and `moment` in rocket axes.

    One body (`inertia` is `(3, 3)`, the vectors `(3,)`) or a batch with one inertia per member
    (`inertia` `(N, 3, 3)`, the vectors `(N, 3)`, `q` `(N, 4)`)."""
    omega = np.asarray(omega, dtype=float)
    moment = np.asarray(moment, dtype=float)
    inertia = np.asarray(inertia, dtype=float)
    angular_momentum = np.einsum("...ij,...j->...i", inertia, omega)
    rhs = moment - cross(omega, angular_momentum)
    omega_dot = np.linalg.solve(inertia, rhs[..., np.newaxis])[..., 0]
    return quaternion_rate(q, omega), omega_dot
