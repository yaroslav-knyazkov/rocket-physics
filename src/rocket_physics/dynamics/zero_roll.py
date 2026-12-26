"""`dynamics/zero_roll.py` -- L2: the attitude of the point mass, for sensors (architecture-dof-ekf
§4.10). The point mass has no attitude state; its sensors need one, so they take the *zero-roll
frame*:

    x_b = v_rel / |v_rel|               (the rail direction on the rail or at rest)
    y_b = (e_D x x_b) / |e_D x x_b|     (the horizontal one; `fallback_normal` when x_b is vertical)
    z_b = x_b x y_b

and its rate in body axes follows from `dx_b/dt = (I - x_b x_b^T) a_rel / |v_rel|`. The roll rate of
a vertical flight is undefined and reads 0. Vectors are `(N, 3)`, frames `(N, 3, 3)` with the body
axes as columns (body -> NED), as `loads.BodyAxes.R`.

Implements: eq:flight:zero-roll-frame
Implements: eq:flight:zero-roll-rate
"""

from __future__ import annotations

import numpy as np

from rocket_physics.dynamics.axis import direction, norm
from rocket_physics.types.frames import REST_SPEED_EPS

#: `|e_D x x_b|` below this is a vertical axis: the horizontal reference is not defined.
VERTICAL_EPS = 1e-6

_DOWN = np.array([0.0, 0.0, 1.0])
_DEFAULT_FALLBACK = np.array([0.0, 1.0, 0.0])


def _frame(
    v_rel: np.ndarray,
    rail_direction: np.ndarray,
    pinned: np.ndarray | None,
    fallback_normal: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """`(x, y, z, |c|, speed, free)`: the axes, `|e_D x x|`, `|v_rel|`, and where the air gives the
    axis (a member that is not pinned and moves through the air)."""
    speed = norm(v_rel)
    free = speed >= REST_SPEED_EPS
    if pinned is not None:
        free = free & ~pinned
    x = np.where(free[:, np.newaxis], direction(v_rel, speed), rail_direction)
    c = np.cross(_DOWN, x)
    c_norm = norm(c)
    horizontal = c_norm >= VERTICAL_EPS
    fallback = np.broadcast_to(np.asarray(fallback_normal, dtype=float), x.shape)
    safe = np.where(horizontal, c_norm, 1.0)[:, np.newaxis]
    y = np.where(horizontal[:, np.newaxis], c / safe, fallback)
    z = np.cross(x, y)
    return x, y, z, c_norm, speed, free


def zero_roll_axes(
    v_rel: np.ndarray,
    rail_direction: np.ndarray,
    pinned: np.ndarray | None = None,
    fallback_normal: np.ndarray = _DEFAULT_FALLBACK,
) -> np.ndarray:
    """The zero-roll frame `(N, 3, 3)` of members moving at `v_rel` through the air.
    `rail_direction` `(N, 3)` is the axis where the air gives none (below `REST_SPEED_EPS`) or
    where `pinned` `(N,)` says the member is on the rail. `fallback_normal` is `y_b` of a vertical
    axis (the rail plane's normal).

    Implements: eq:flight:zero-roll-frame
    """
    x, y, z, *_ = _frame(v_rel, rail_direction, pinned, fallback_normal)
    return np.stack([x, y, z], axis=-1)


def zero_roll_rate(
    v_rel: np.ndarray,
    a_rel: np.ndarray,
    rail_direction: np.ndarray,
    pinned: np.ndarray | None = None,
    fallback_normal: np.ndarray = _DEFAULT_FALLBACK,
) -> np.ndarray:
    """The angular velocity `(N, 3)` of the zero-roll frame in its own axes, from the relative
    acceleration `a_rel = dv/dt` (`dv_air/dt` neglected). Zero for a member that is pinned or
    that the air gives no axis.

    Implements: eq:flight:zero-roll-rate
    """
    x, y, z, c_norm, speed, free = _frame(v_rel, rail_direction, pinned, fallback_normal)
    safe_speed = np.where(free, speed, 1.0)[:, np.newaxis]
    x_dot = (a_rel - np.sum(a_rel * x, axis=-1, keepdims=True) * x) / safe_speed
    horizontal = c_norm >= VERTICAL_EPS
    roll = np.where(
        horizontal,
        np.sum(np.cross(_DOWN, x_dot) * z, axis=-1) / np.where(horizontal, c_norm, 1.0),
        0.0,
    )
    omega = np.stack([roll, -np.sum(x_dot * z, axis=-1), np.sum(x_dot * y, axis=-1)], axis=-1)
    return np.where(free[:, np.newaxis], omega, 0.0)
