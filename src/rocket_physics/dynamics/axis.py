"""`dynamics/axis.py` -- L2: where the rocket axis `x_r` points, one small function per model
(architecture-eci-frames §6.3, §6.4). Vectors are `(N, 3)`.
"""

from __future__ import annotations

import numpy as np

from rocket_physics.types.frames import REST_SPEED_EPS


def norm(vector: np.ndarray) -> np.ndarray:
    """`|vector|` over the last axis (faster than `np.linalg.norm` on the small arrays here)."""
    return np.sqrt(np.sum(vector * vector, axis=-1))


def unit(vector: np.ndarray, fallback: np.ndarray) -> np.ndarray:
    """`vector / |vector|`, or `fallback` where `|vector|` is below `REST_SPEED_EPS`."""
    length = norm(vector)[..., np.newaxis]
    too_short = length < REST_SPEED_EPS
    return np.where(too_short, fallback, vector / np.where(too_short, 1.0, length))


def point_mass_axis(v_rel: np.ndarray, rail_direction: np.ndarray) -> np.ndarray:
    """The point mass points into the relative wind: `x_r = unit(v_rel)`. At rest relative to the
    air it points along the rail."""
    return unit(v_rel, rail_direction)
