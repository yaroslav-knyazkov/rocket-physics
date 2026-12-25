"""`dynamics/rail.py` -- L2: the launch rail of the vector point mass, integrated in
`(s, s_dot, m)`: travel, speed along the rail, mass (architecture-eci-frames §6.5).

Implements: eq:rail:kinematics
Implements: eq:rail:along
Implements: eq:rail:holddown

On the rail the vehicle has one degree of freedom along the fixed direction `e`. The force is
the same sum as in free flight; only its component along `e` moves the vehicle. While thrust
does not lift it (`s_dot <= 0`, `s <= 0`, `s_ddot <= 0`) it is held at rest on the pad, mass
still burning. The pad is the origin of the state, so `pos = s e`.
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np

from rocket_physics.dynamics.translational import ForceSources, ModelOutput, StepRHS, total_force

#: A member starts on the rail only if it is on the pad (within this many metres) and moves
#: along it.
ON_PAD_TOL = 1e-9


def to_rail_state(y: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
    """`(pos, vel, m)` -> `(s, s_dot, m)`, shape `(N, 3)`."""
    s = np.sum(y[:, 0:3] * rail_direction, axis=-1)
    s_dot = np.sum(y[:, 3:6] * rail_direction, axis=-1)
    return np.stack([s, s_dot, y[:, 6]], axis=-1)


def from_rail_state(r: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
    """`(s, s_dot, m)` -> `(pos, vel, m)`, shape `(N, 7)`."""
    return np.concatenate(
        [r[:, 0:1] * rail_direction, r[:, 1:2] * rail_direction, r[:, 2:3]], axis=-1
    )


def starts_on_rail(y0: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
    """Per member: at the pad, moving (if at all) along the rail. An airborne start is not."""
    off_rail_velocity = y0[:, 3:6] - np.sum(y0[:, 3:6] * rail_direction, -1, keepdims=True) * (
        rail_direction
    )
    at_pad = np.linalg.norm(y0[:, 0:3], axis=-1) <= ON_PAD_TOL
    along_rail = np.linalg.norm(off_rail_velocity, axis=-1) <= ON_PAD_TOL
    return at_pad & along_rail


def make_rail_rhs(
    sources: ForceSources,
    mass_flow_rate: Callable[[float], ModelOutput],
    rail_direction: np.ndarray,
    friction: float = 0.0,
) -> StepRHS:
    """The rail RHS on `(N, 3)` states; the rocket axis is the rail direction. Sliding friction
    is `mu N` against the motion, `N = |F - (F.e) e|` the force pressing on the rail; at rest it
    cancels the push along the rail up to `mu N`."""

    def rhs(t: float, r: np.ndarray, step: int) -> np.ndarray:
        s, s_dot, mass = r[:, 0], r[:, 1], r[:, 2]
        force = total_force(
            sources,
            t,
            step,
            s[:, np.newaxis] * rail_direction,
            s_dot[:, np.newaxis] * rail_direction,
            mass,
            lambda v_hat: rail_direction,
            axial_only=False,  # the rail reaction takes the sideways part
        )
        along = np.sum(rail_direction * force, axis=-1)  # F.e
        sideways = friction * np.linalg.norm(force - along[:, np.newaxis] * rail_direction, axis=-1)
        resisting = np.where(
            s_dot != 0.0, sideways * np.sign(s_dot), np.clip(along, -sideways, sideways)
        )
        s_ddot = (along - resisting) / mass
        held = (s_dot <= 0.0) & (s <= 0.0) & (s_ddot <= 0.0)
        dr = np.empty_like(r)
        dr[:, 0] = np.where(held, 0.0, s_dot)
        dr[:, 1] = np.where(held, 0.0, s_ddot)
        dr[:, 2] = -np.asarray(mass_flow_rate(t))
        return dr

    return rhs
